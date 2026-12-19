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
    scan      lidar points of the latest scan (vehicle A)
    done      outcome and metrics of the run (one per vehicle)

Comparison mode (``POST /api/run`` with ``compare`` = {planner, controller, plant}):
a second vehicle B runs at the same time in a copy of the world; plan, state,
event and done messages carry ``car`` = "a" or "b". With the same planner both
vehicles share one plan, so the difference comes from the controller or the
execution model alone (e.g. ideal kinematic vs. dynamic plant). Obstacles and
pedestrians that appear in A's world are copied into B's at the same moment.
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


def scene_message(sc, cars: dict | None = None) -> dict:
    """World of a scenario; ``cars`` = {"a": {planner, controller, plant}, "b": {...}} in comparison mode."""
    v = sc.vehicle
    return {"type": "scene", "name": sc.name, "description": sc.description, "bounds": list(sc.bounds),
            "slope": {"deg": float(sc.plant.get("slope_deg", 0.0)), "dir_deg": float(sc.plant.get("slope_dir_deg", 0.0))},
            "compare": {k: {kk: c[kk] for kk in ("planner", "controller", "plant")} for k, c in cars.items()}
            if cars else None,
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
        self.pending: dict[str, list[dict]] = {"a": [], "b": []}   # events for vehicle A / B
        self.snapshot: dict = {}           # latest scene / plans / status for late joiners
        self.selection = {"scenario": list_scenarios()[0], "planner": "hybrid_astar", "controller": "lqr",
                          "plant": "dynamic", "compare": None}
        self.running = False
        self.t_sim = 0.0

    # ------------------------------------------------------------ messaging
    def publish(self, msg: dict) -> None:
        msg = _clean(msg)
        t = msg["type"]
        if t == "scene":
            self.snapshot = {"scene": msg, "plans": [], "status": None, "done": {}, "search": None}
        elif t == "search":
            self.snapshot["search"] = msg
        elif t == "plan":
            self.snapshot.setdefault("plans", []).append(msg)
        elif t == "status":
            self.snapshot[t] = msg
        elif t == "done":
            self.snapshot.setdefault("done", {})[msg.get("car", "a")] = msg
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
            if snap.get("status"):
                q.put(snap["status"])
            for m in (snap.get("done") or {}).values():
                q.put(m)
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

    def start(self, scenario: str, planner: str, controller: str, plant: str, compare: dict | None = None) -> None:
        """Run one vehicle (A) or, with ``compare`` = {planner, controller, plant}, a second
        vehicle (B) at the same time in a copy of the same world."""
        for pl, ct, pk in [(planner, controller, plant)] + \
                ([(compare.get("planner"), compare.get("controller"), compare.get("plant"))] if compare else []):
            if pl not in PLANNER_LABELS or ct not in TRACKER_LABELS or pk not in PLANTS:
                raise ValueError("unknown planner / controller / plant")
        self.stop()
        self.selection = {"scenario": scenario, "planner": planner, "controller": controller, "plant": plant,
                          "compare": dict(compare) if compare else None}
        self.abort.clear()
        self.unpaused.set()
        with self.lock:
            self.pending = {"a": [], "b": []}
        self.running = True
        self.thread = threading.Thread(target=self._run, args=(scenario, planner, controller, plant, compare),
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

    def _push(self, car: str, event: dict) -> None:
        with self.lock:
            self.pending[car].append(event)

    def _take(self, car: str) -> list[dict]:
        with self.lock:
            new, self.pending[car] = self.pending[car], []
        return new

    def add_obstacle(self, path_fraction: float = 0.5, size: float = 0.5) -> bool:
        """Drop a cone on vehicle A's remaining path (mirrored into B's world when it appears)."""
        if not self.running:
            return False
        self._push("a", {"type": "obstacle_on_path", "time": self.t_sim, "path_fraction": path_fraction,
                         "size": size, "lateral": 0.0})
        return True

    def add_pedestrian(self, ahead: float = 5.0, cross: float = 3.0, speed: float = 1.0) -> bool:
        """Send a pedestrian across vehicle A's remaining plan, ``ahead`` metres in front of it."""
        if not self.running:
            return False
        self._push("a", {"type": "moving_obstacle", "time": self.t_sim, "ahead": ahead, "cross": cross,
                         "speed": speed, "size": 0.5})
        return True

    # ------------------------------------------------------------ simulation thread
    def _run(self, scenario, planner, controller, plant, compare=None):
        try:
            sc = load_scenario(scenario)
            cars = {"a": {"planner": planner, "controller": controller, "plant": plant}}
            if compare:
                cars["b"] = {k: compare[k] for k in ("planner", "controller", "plant")}
            self.publish(scene_message(sc, cars if compare else None))
            margin = sc.planner.get("margin", DEFAULT_MARGIN)
            self.status(f"Planlanıyor: {PLANNER_LABELS[planner]} ...")
            plan = plan_case(sc, planner, seed=sc.seed, margin=margin, record_search=True)
            cars["a"]["plan"] = plan
            if compare:
                if compare["planner"] == planner:       # same plan, executed differently
                    cars["b"]["plan"], cars["b"]["same_plan"] = plan, True
                else:
                    self.status(f"Planlanıyor (B): {PLANNER_LABELS[compare['planner']]} ...")
                    cars["b"]["plan"] = plan_case(sc, compare["planner"], seed=sc.seed, margin=margin)
            if self.abort.is_set():
                return
            search = plan.meta.pop("search", None) or {}
            t_s = t_i = t_p = 0.0
            if plan.success:
                edges = search.get("edges", np.zeros((0, 5)))
                t_s, t_i, t_p = intro_durations(len(edges), len(search.get("iterates", [])))
                self.publish({"type": "search", "planner": planner, "edges": edges,
                              "iterates": [[x, y] for x, y in search.get("iterates", [])],
                              "warm": list(search["warm"]) if search.get("warm") is not None else None,
                              "nodes_expanded": plan.nodes_expanded, "plan_time": plan.plan_time,
                              "direction": plan.meta.get("direction"),
                              "t_search": t_s, "t_iter": t_i, "t_path": t_p})
            for car, c in cars.items():
                pr = c["plan"]
                if not pr.success:
                    self.publish({"type": "plan", "car": car, "success": False, "reason": pr.reason,
                                  "detail": pr.detail, "plan_time": pr.plan_time})
                    self.publish({"type": "done", "car": car, "outcome": f"PLAN_FAIL:{pr.reason}", "metrics": {}})
                elif not c.get("same_plan"):
                    msg = path_message(pr.path)
                    msg.update(car=car, plan_time=pr.plan_time)
                    self.publish(msg)
            runnable = [car for car, c in cars.items() if c["plan"].success]
            if not runnable:
                self.running = False
                self.status("Plan bulunamadı")
                return
            if self.realtime and plan.success:     # the vehicle waits while the planning is displayed
                self.status(f"Planlama gösteriliyor: {PLANNER_LABELS[planner]} ({plan.nodes_expanded} düğüm, "
                            f"{plan.plan_time:.2f} s)")
                t_end = time.perf_counter() + (t_s + t_i + t_p) / max(self.speed, 0.25)
                while time.perf_counter() < t_end and not self.abort.is_set():
                    time.sleep(0.05)
                if self.abort.is_set():
                    return
            self.status("Yürütülüyor", t=0.0)
            self.t_sim = 0.0
            t0 = time.perf_counter()
            mirror = "b" in runnable and "a" in runnable
            workers = [threading.Thread(target=self._execute, args=(car, sc, cars[car], margin, t0, mirror),
                                        daemon=True, name=f"live3d-{car}") for car in runnable[1:]]
            for w in workers:
                w.start()
            self._execute(runnable[0], sc, cars[runnable[0]], margin, t0, mirror)
            for w in workers:
                while w.is_alive():
                    w.join(timeout=0.2)
            if self.abort.is_set():
                return
            self.running = False
            self.status("Bitti", t=self.t_sim)
        except Abort:
            self.running = False
        except Exception as exc:  # pragma: no cover - reported to the page
            self.running = False
            self.publish({"type": "error", "text": f"{type(exc).__name__}: {exc}",
                          "trace": traceback.format_exc()[-2000:]})

    def _execute(self, car: str, sc, c: dict, margin: float, t0: float, mirror: bool) -> None:
        """Execute one vehicle's plan step by step and stream it. In comparison mode
        vehicle B runs in a copy of the world without the scenario's own events: every
        obstacle or pedestrian that appears in A's world is copied into B's at the
        same moment, so both vehicles meet the same situation."""
        try:
            if car == "b":
                sc = load_scenario(sc.name)
                sc.events = []
            wall = {"t0": t0, "sim0": 0.0}
            sent = {"paths": 1, "events": 0}      # paths[0] is the plan sent before
            first = {"v": True}

            def unsent_paths(new_paths):
                """new_paths holds the paths appended since the previous step; the very
                first call also contains the original plan, which was already sent."""
                skip = 1 if first["v"] else 0
                first["v"] = False
                sent["paths"] += len(new_paths) - skip
                return new_paths[skip:]

            def on_step(st):
                if self.abort.is_set():
                    raise Abort
                if not self.unpaused.is_set():
                    self.unpaused.wait()
                    if self.abort.is_set():
                        raise Abort
                    wall["t0"], wall["sim0"] = time.perf_counter(), st["t"]
                if car == "a":
                    self.t_sim = st["t"]
                sent["events"] += len(st["events"])
                for e in st["events"]:
                    self.publish({"type": "event", "car": car, "event": e})
                    if car == "a" and mirror:
                        if e["type"] == "obstacle_added":
                            self._push("b", {"type": "obstacle", "time": st["t"], "polygon": e["polygon"]})
                        elif e["type"] == "mover_appeared":
                            self._push("b", {"type": "moving_obstacle", "time": st["t"],
                                             **{k: e[k] for k in ("from", "to", "speed", "size", "loop")}})
                for p in unsent_paths(st["new_paths"]):
                    msg = path_message(p, replan=True)
                    msg["car"] = car
                    self.publish(msg)
                    if self.realtime and car == "a":      # let the new plan be drawn before driving on
                        time.sleep(1.0 / max(self.speed, 0.25))
                        wall["t0"], wall["sim0"] = time.perf_counter(), st["t"]
                if st["scan"] is not None and car == "a":
                    self.publish({"type": "scan", "t": st["scan"]["t"], "origin": st["scan"]["origin"],
                                  "points": st["scan"]["points"]})
                self.publish({"type": "state", "car": car,
                              **{k: st[k] for k in ("t", "x", "y", "yaw", "v", "delta", "delta_cmd",
                                                    "gear", "cte", "phase", "replans", "movers")}})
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
                return self._take(car)

            ex = execute(sc, c["plan"].path, make_tracker(c["controller"], sc.vehicle), ExecConfig(plant=c["plant"]),
                         seed=sc.seed, planner=make_planner(c["planner"]), margin=margin, on_step=on_step)
            for e in ex.events[sent["events"]:]:       # logged after the last step (e.g. a failed replan)
                self.publish({"type": "event", "car": car, "event": e})
            for p in ex.paths[sent["paths"]:]:
                msg = path_message(p, replan=True)
                msg["car"] = car
                self.publish(msg)
            self.publish({"type": "done", "car": car, "outcome": ex.metrics["outcome"], "metrics": ex.metrics,
                          "success": ex.success})
        except Abort:
            pass
        except Exception as exc:  # pragma: no cover - reported to the page
            self.publish({"type": "error", "text": f"{car.upper()}: {type(exc).__name__}: {exc}",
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
                sel = {**sim.selection, **{k: body[k] for k in ("scenario", "planner", "controller", "plant", "compare")
                                           if k in body}}
                sim.start(sel["scenario"], sel["planner"], sel["controller"], sel["plant"], sel.get("compare"))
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
            if path == "/api/pedestrian":
                ok = sim.add_pedestrian(float(body.get("ahead", 5.0)), float(body.get("cross", 3.0)),
                                        float(body.get("speed", 1.0)))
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
