"""Live 3D simulation: a local HTTP server (standard library only) that runs the
plan -> execute pipeline step by step in Python and streams every control step
to a three.js page in the browser.

    python -m autopark.sim --live3d            # opens http://127.0.0.1:8765/

The physics stays in Python (``vehicle/plant.py`` through ``sim/executor.py``);
the page only draws what it receives. Transport is Server-Sent Events
(``GET /api/stream``, one JSON message per event); commands are small JSON
POSTs. The server binds to 127.0.0.1 only and serves files from
``simulation/viewer3d`` (page + bundled three.js), so it works offline.

Messages (``type`` field):
    hello     options (scenarios, planners, controllers) and current status
    scene     world of the selected scenario (bounds, obstacles, slots, start, goal, vehicle)
    status    phase text (planning, executing, paused, ...)
    search    recorded search of the planner (tree edges, TrajOpt iterates) and the
              durations of the planning display; the vehicle waits until it has been shown
    plan      plan result (path or failure reason); also sent for every replan
    state     one control step: pose, speed, steering, gear, cross-track error, phase
    event     world/monitor events: obstacle_added, obstacle_detected, PLAN_INVALIDATED, replan, cusp, ...
    scan      lidar points of the latest scan
    done      outcome and metrics of the run
    error     an exception message
"""
from __future__ import annotations

import json
import math
import queue
import threading
import time
import traceback
import webbrowser
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path as FsPath

import numpy as np

from ..controllers.trackers import TRACKER_LABELS, make_tracker
from ..planners import PLANNER_LABELS, make_planner
from ..sim.executor import ExecConfig, execute
from ..sim.pipeline import DEFAULT_MARGIN, plan_case
from ..sim.scenario import list_scenarios, load_scenario
from .drawing import intro_durations

ROOT = FsPath(__file__).resolve().parents[3]
VIEWER_DIR = ROOT / "simulation" / "viewer3d"
STATIC = {
    "/": (VIEWER_DIR / "live.html", "text/html; charset=utf-8"),
    "/live.html": (VIEWER_DIR / "live.html", "text/html; charset=utf-8"),
    "/vendor/three.min.js": (VIEWER_DIR / "vendor" / "three.min.js", "text/javascript; charset=utf-8"),
}
PLANTS = {"dynamic": "Dinamik tesis", "kinematic": "İdeal kinematik"}


class Abort(Exception):
    """Raised inside the step callback to stop the running simulation."""


def _clean(o):
    """JSON-safe copy: numpy -> python, NaN/inf -> None."""
    if isinstance(o, dict):
        return {str(k): _clean(v) for k, v in o.items() if not str(k).startswith("_")}
    if isinstance(o, (list, tuple)):
        return [_clean(v) for v in o]
    if isinstance(o, np.ndarray):
        return _clean(o.tolist())
    if isinstance(o, (np.floating, float)):
        f = float(o)
        return None if not math.isfinite(f) else round(f, 4)
    if isinstance(o, np.integer):
        return int(o)
    if isinstance(o, np.bool_):
        return bool(o)
    return o


def scene_message(sc) -> dict:
    v = sc.vehicle
    return {"type": "scene", "name": sc.name, "description": sc.description, "bounds": list(sc.bounds),
            "obstacles": [o.tolist() for o in sc.obstacles],
            "labels": [np.asarray(lab["poly"]).tolist() for lab in sc.labels],
            "start": sc.start.tolist(), "goal": sc.goal.tolist(), "perception": sc.perception,
            "vehicle": {"name": v.name, "L": v.wheelbase, "length": v.length, "width": v.width,
                        "rear_overhang": v.rear_overhang, "max_steer": v.max_steer,
                        "min_turn_radius": v.min_turn_radius}}


def path_message(path, replan: bool = False, stride: int = 2) -> dict:
    s = slice(None, None, stride)
    return {"type": "plan", "success": True, "replan": replan, "length": path.length, "cusps": path.n_cusps,
            "x": path.x[s], "y": path.y[s], "gear": path.gear[s]}


class LiveSim:
    """One simulation at a time, shared by all connected browser tabs."""

    def __init__(self):
        self.clients: list[queue.Queue] = []
        self.lock = threading.Lock()
        self.thread: threading.Thread | None = None
        self.abort = threading.Event()
        self.unpaused = threading.Event()
        self.unpaused.set()
        self.speed = 1.0
        self.realtime = True               # False: run as fast as possible (tests)
        self.pending_events: list[dict] = []
        self.snapshot: dict = {}           # latest scene / plans / status for late joiners
        self.selection = {"scenario": list_scenarios()[0], "planner": "hybrid_astar", "controller": "lqr",
                          "plant": "dynamic"}
        self.running = False
        self.t_sim = 0.0

    # ------------------------------------------------------------ messaging
    def publish(self, msg: dict) -> None:
        msg = _clean(msg)
        t = msg["type"]
        if t == "scene":
            self.snapshot = {"scene": msg, "plans": [], "status": None, "done": None, "search": None}
        elif t == "search":
            self.snapshot["search"] = msg
        elif t == "plan":
            self.snapshot.setdefault("plans", []).append(msg)
        elif t in ("status", "done"):
            self.snapshot[t] = msg
        with self.lock:
            clients = list(self.clients)
        for q in clients:
            q.put(msg)

    def status(self, text: str, **kw) -> None:
        self.publish({"type": "status", "text": text, "running": self.running,
                      "paused": not self.unpaused.is_set(), "speed": self.speed, **kw})

    def hello(self) -> dict:
        return _clean({"type": "hello", "scenarios": [{"name": n} for n in list_scenarios()],
                       "planners": PLANNER_LABELS, "controllers": TRACKER_LABELS, "plants": PLANTS,
                       "selection": self.selection, "running": self.running,
                       "paused": not self.unpaused.is_set(), "speed": self.speed})

    def subscribe(self) -> queue.Queue:
        q: queue.Queue = queue.Queue()
        q.put(self.hello())
        snap = dict(self.snapshot)
        if snap.get("scene"):
            q.put(snap["scene"])
            if snap.get("search"):
                q.put(snap["search"])
            for p in snap.get("plans", []):
                q.put(p)
            for k in ("status", "done"):
                if snap.get(k):
                    q.put(snap[k])
        with self.lock:
            self.clients.append(q)
        return q

    def unsubscribe(self, q) -> None:
        with self.lock:
            if q in self.clients:
                self.clients.remove(q)

    # ------------------------------------------------------------ commands
    def select(self, scenario: str) -> None:
        """Show a scenario without running it."""
        self.stop()
        sc = load_scenario(scenario)
        self.selection["scenario"] = sc.name
        self.publish(scene_message(sc))
        self.status("Senaryo yüklendi. 'Planla + Yürüt' ile başlatın.")

    def start(self, scenario: str, planner: str, controller: str, plant: str) -> None:
        if planner not in PLANNER_LABELS or controller not in TRACKER_LABELS or plant not in PLANTS:
            raise ValueError("unknown planner / controller / plant")
        self.stop()
        self.selection = {"scenario": scenario, "planner": planner, "controller": controller, "plant": plant}
        self.abort.clear()
        self.unpaused.set()
        self.pending_events = []
        self.running = True
        self.thread = threading.Thread(target=self._run, args=(scenario, planner, controller, plant),
                                       daemon=True, name="live3d-sim")
        self.thread.start()

    def stop(self) -> None:
        if self.thread is not None and self.thread.is_alive():
            self.abort.set()
            self.unpaused.set()
            self.thread.join(timeout=60)
        self.thread = None
        self.running = False

    def pause(self, paused: bool) -> None:
        if paused:
            self.unpaused.clear()
        else:
            self.unpaused.set()
        self.status("Duraklatıldı" if paused else "Yürütülüyor", t=self.t_sim)

    def set_speed(self, speed: float) -> None:
        self.speed = float(min(max(speed, 0.1), 20.0))
        last = (self.snapshot.get("status") or {}).get("text", "")
        self.status(last if not self.running else ("Duraklatıldı" if not self.unpaused.is_set() else "Yürütülüyor"),
                    t=self.t_sim)

    def add_obstacle(self, path_fraction: float = 0.5, size: float = 0.5) -> bool:
        if not self.running:
            return False
        self.pending_events.append({"type": "obstacle_on_path", "time": self.t_sim, "path_fraction": path_fraction,
                                    "size": size, "lateral": 0.0})
        return True

    # ------------------------------------------------------------ simulation thread
    def _run(self, scenario, planner, controller, plant):
        try:
            sc = load_scenario(scenario)
            self.publish(scene_message(sc))
            margin = sc.planner.get("margin", DEFAULT_MARGIN)
            self.status(f"Planlanıyor: {PLANNER_LABELS[planner]} ...")
            plan = plan_case(sc, planner, seed=sc.seed, margin=margin, record_search=True)
            if self.abort.is_set():
                return
            if not plan.success:
                self.publish({"type": "plan", "success": False, "reason": plan.reason, "detail": plan.detail,
                              "plan_time": plan.plan_time})
                self.running = False
                self.publish({"type": "done", "outcome": f"PLAN_FAIL:{plan.reason}", "metrics": {}})
                self.status("Plan bulunamadı")
                return
            search = plan.meta.pop("search", None) or {}
            edges = search.get("edges", np.zeros((0, 5)))
            t_s, t_i, t_p = intro_durations(len(edges), len(search.get("iterates", [])))
            self.publish({"type": "search", "planner": planner, "edges": edges,
                          "iterates": [[x, y] for x, y in search.get("iterates", [])],
                          "warm": list(search["warm"]) if search.get("warm") is not None else None,
                          "nodes_expanded": plan.nodes_expanded, "plan_time": plan.plan_time,
                          "direction": plan.meta.get("direction"),
                          "t_search": t_s, "t_iter": t_i, "t_path": t_p})
            msg = path_message(plan.path)
            msg["plan_time"] = plan.plan_time
            self.publish(msg)
            if self.realtime:                 # the vehicle waits while the planning is displayed
                self.status(f"Planlama gösteriliyor: {PLANNER_LABELS[planner]} ({plan.nodes_expanded} düğüm, "
                            f"{plan.plan_time:.2f} s)")
                t_end = time.perf_counter() + (t_s + t_i + t_p) / max(self.speed, 0.25)
                while time.perf_counter() < t_end and not self.abort.is_set():
                    time.sleep(0.05)
                if self.abort.is_set():
                    return
            self.status("Yürütülüyor", t=0.0)
            wall = {"t0": time.perf_counter(), "sim0": 0.0}
            sent = {"events": 0, "paths": 1}          # paths[0] is the plan sent above
            self.t_sim = 0.0

            def ex_paths_unsent(new_paths):
                """new_paths holds the paths appended since the previous step; the very
                first call also contains the original plan, which was already sent."""
                skip = 1 if sent["paths"] == 1 and st_first["v"] else 0
                st_first["v"] = False
                sent["paths"] += len(new_paths) - skip
                return new_paths[skip:]

            st_first = {"v": True}

            def on_step(st):
                if self.abort.is_set():
                    raise Abort
                if not self.unpaused.is_set():
                    self.unpaused.wait()
                    if self.abort.is_set():
                        raise Abort
                    wall["t0"], wall["sim0"] = time.perf_counter(), st["t"]
                self.t_sim = st["t"]
                for e in st["events"]:
                    self.publish({"type": "event", "event": e})
                sent["events"] += len(st["events"])
                for p in ex_paths_unsent(st["new_paths"]):
                    self.publish(path_message(p, replan=True))
                    if self.realtime:         # let the new plan be drawn before driving on
                        time.sleep(1.0 / max(self.speed, 0.25))
                        wall["t0"], wall["sim0"] = time.perf_counter(), st["t"]
                if st["scan"] is not None:
                    self.publish({"type": "scan", "t": st["scan"]["t"], "origin": st["scan"]["origin"],
                                  "points": st["scan"]["points"]})
                self.publish({"type": "state", **{k: st[k] for k in ("t", "x", "y", "yaw", "v", "delta", "delta_cmd",
                                                                     "gear", "cte", "phase", "replans")}})
                # pace to the wall clock (speed x real time)
                if self.realtime:
                    target = wall["t0"] + (st["t"] - wall["sim0"]) / self.speed
                    while True:
                        d = target - time.perf_counter()
                        if d <= 0 or self.abort.is_set():
                            break
                        time.sleep(min(d, 0.05))
                        if self.speed_changed(wall, st["t"]):
                            target = wall["t0"] + (st["t"] - wall["sim0"]) / self.speed
                new, self.pending_events = self.pending_events, []
                return new

            replanner = make_planner(planner if planner != "trajopt" else "hybrid_astar")
            ex = execute(sc, plan.path, make_tracker(controller, sc.vehicle), ExecConfig(plant=plant), seed=sc.seed,
                         planner=replanner, margin=margin, on_step=on_step)
            for e in ex.events[sent["events"]:]:       # logged after the last step (e.g. a failed replan)
                self.publish({"type": "event", "event": e})
            for p in ex.paths[sent["paths"]:]:
                self.publish(path_message(p, replan=True))
            self.running = False
            self.publish({"type": "done", "outcome": ex.metrics["outcome"], "metrics": ex.metrics,
                          "success": ex.success})
            self.status("Bitti", t=self.t_sim)
        except Abort:
            self.running = False
        except Exception as exc:  # pragma: no cover - reported to the page
            self.running = False
            self.publish({"type": "error", "text": f"{type(exc).__name__}: {exc}",
                          "trace": traceback.format_exc()[-2000:]})

    def speed_changed(self, wall, t_now) -> bool:
        """Re-anchor the wall clock when the speed was changed during a wait."""
        if wall.get("speed") != self.speed:
            wall["speed"] = self.speed
            wall["t0"], wall["sim0"] = time.perf_counter(), t_now
            return True
        return False


class Handler(BaseHTTPRequestHandler):
    sim: LiveSim = None  # set by make_server
    server_version = "autopark-live3d/1.0"

    def log_message(self, fmt, *args):   # keep the console quiet
        pass

    def _json(self, obj, code=HTTPStatus.OK):
        data = json.dumps(_clean(obj), ensure_ascii=False).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        path = self.path.split("?")[0]
        if path in STATIC:
            f, ctype = STATIC[path]
            data = f.read_bytes()
            self.send_response(HTTPStatus.OK)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(data)
        elif path == "/api/options":
            self._json(self.sim.hello())
        elif path == "/api/stream":
            self._stream()
        else:
            self.send_error(HTTPStatus.NOT_FOUND)

    def _stream(self):
        self.send_response(HTTPStatus.OK)
        self.send_header("Content-Type", "text/event-stream; charset=utf-8")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Connection", "keep-alive")
        self.end_headers()
        q = self.sim.subscribe()
        try:
            while True:
                try:
                    msg = q.get(timeout=10.0)
                    payload = json.dumps(msg, ensure_ascii=False)
                    self.wfile.write(f"data: {payload}\n\n".encode("utf-8"))
                except queue.Empty:
                    self.wfile.write(b": keep-alive\n\n")
                self.wfile.flush()
        except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError, OSError):
            pass
        finally:
            self.sim.unsubscribe(q)

    def do_POST(self):
        n = int(self.headers.get("Content-Length") or 0)
        try:
            body = json.loads(self.rfile.read(n) or b"{}")
        except json.JSONDecodeError:
            return self._json({"ok": False, "error": "invalid JSON"}, HTTPStatus.BAD_REQUEST)
        sim, path = self.sim, self.path.split("?")[0]
        try:
            if path == "/api/run":
                sel = {**sim.selection, **{k: body[k] for k in ("scenario", "planner", "controller", "plant")
                                           if k in body}}
                sim.start(sel["scenario"], sel["planner"], sel["controller"], sel["plant"])
                return self._json({"ok": True, "selection": sel})
            if path == "/api/select":
                sim.select(body["scenario"])
                return self._json({"ok": True})
            if path == "/api/pause":
                sim.pause(bool(body.get("paused", True)))
                return self._json({"ok": True, "paused": not sim.unpaused.is_set()})
            if path == "/api/speed":
                sim.set_speed(float(body.get("speed", 1.0)))
                return self._json({"ok": True, "speed": sim.speed})
            if path == "/api/obstacle":
                ok = sim.add_obstacle(float(body.get("path_fraction", 0.5)), float(body.get("size", 0.5)))
                return self._json({"ok": ok, "error": None if ok else "çalışan bir simülasyon yok"})
            if path == "/api/stop":
                sim.stop()
                sim.status("Durduruldu")
                return self._json({"ok": True})
        except (KeyError, ValueError) as exc:
            return self._json({"ok": False, "error": str(exc)}, HTTPStatus.BAD_REQUEST)
        self.send_error(HTTPStatus.NOT_FOUND)


def make_server(port: int = 8765, sim: LiveSim | None = None, host: str = "127.0.0.1") -> ThreadingHTTPServer:
    """Create the server; if ``port`` is busy the next free ports are tried (0 = any free port)."""
    sim = sim or LiveSim()
    handler = type("LiveHandler", (Handler,), {"sim": sim})
    last = None
    for p in ([port] if port == 0 else range(port, port + 20)):
        try:
            srv = ThreadingHTTPServer((host, p), handler)
            srv.daemon_threads = True
            srv.sim = sim
            return srv
        except OSError as exc:
            last = exc
    raise OSError(f"no free port in {port}..{port + 19}") from last


def serve(port: int = 8765, open_browser: bool = True, scenario: str | None = None) -> None:
    srv = make_server(port)
    url = f"http://127.0.0.1:{srv.server_address[1]}/"
    if scenario:
        srv.sim.select(scenario)
    print(f"Canlı 3B simülasyon: {url}  (durdurmak için Ctrl+C)", flush=True)
    if open_browser:
        threading.Timer(0.5, lambda: webbrowser.open(url)).start()
    try:
        srv.serve_forever(poll_interval=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        srv.sim.stop()
        srv.server_close()
