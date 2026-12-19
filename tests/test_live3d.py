"""Live 3D simulation server: HTTP endpoints, SSE stream, run / pause / obstacle commands,
and that the executor's step hook does not change the simulation."""
import json
import threading
import time
import urllib.error
import urllib.request

import numpy as np
import pytest

from autopark.controllers.trackers import make_tracker
from autopark.sim.executor import ExecConfig, execute
from autopark.sim.pipeline import plan_case
from autopark.sim.scenario import load_scenario
from autopark.viz.live3d import make_server


@pytest.fixture
def server():
    srv = make_server(port=0)
    th = threading.Thread(target=srv.serve_forever, kwargs={"poll_interval": 0.05}, daemon=True)
    th.start()
    base = f"http://127.0.0.1:{srv.server_address[1]}"
    yield srv, base
    srv.sim.stop()
    srv.shutdown()
    srv.server_close()


class Stream:
    """Collects the Server-Sent Events of /api/stream in a background thread."""

    def __init__(self, base):
        self.msgs: list[dict] = []
        self.resp = urllib.request.urlopen(base + "/api/stream", timeout=30)
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self):
        try:
            for raw in self.resp:
                line = raw.decode("utf-8").strip()
                if line.startswith("data: "):
                    self.msgs.append(json.loads(line[6:]))
        except Exception:
            pass

    def of(self, typ):
        return [m for m in list(self.msgs) if m["type"] == typ]

    def wait(self, pred, timeout=90.0):
        t_end = time.time() + timeout
        while time.time() < t_end:
            if pred():
                return True
            time.sleep(0.05)
        return False

    def close(self):
        self.resp.close()


def post(base, path, body):
    req = urllib.request.Request(base + path, data=json.dumps(body).encode(), method="POST",
                                 headers={"Content-Type": "application/json"})
    with urllib.request.urlopen(req, timeout=30) as r:
        return json.loads(r.read())


def test_static_files_and_options(server):
    _, base = server
    page = urllib.request.urlopen(base + "/").read().decode("utf-8")
    assert "EventSource('/api/stream')" in page and "vendor/three.min.js" in page
    js = urllib.request.urlopen(base + "/vendor/three.min.js")
    assert js.status == 200 and len(js.read()) > 100_000
    opts = json.loads(urllib.request.urlopen(base + "/api/options").read())
    assert any(s["name"].startswith("S07") for s in opts["scenarios"])
    assert set(opts["planners"]) == {"hybrid_astar", "state_lattice", "rrt_star", "trajopt"}
    with pytest.raises(urllib.error.HTTPError):
        urllib.request.urlopen(base + "/../pyproject.toml")


def test_live_run_streams_every_step(server):
    srv, base = server
    srv.sim.realtime = False                     # as fast as possible
    st = Stream(base)
    assert st.wait(lambda: st.of("hello"), 10)
    assert post(base, "/api/run", {"scenario": "S04_angled_45", "planner": "hybrid_astar", "controller": "lqr",
                                   "plant": "kinematic"})["ok"]
    assert st.wait(lambda: st.of("done"), 120), "run did not finish"
    st.close()
    scene, plan, done = st.of("scene")[-1], st.of("plan")[0], st.of("done")[-1]
    states = st.of("state")
    assert scene["name"].startswith("S04") and len(scene["obstacles"]) > 0
    assert plan["success"] and len(plan["x"]) > 10
    assert done["outcome"] == "SUCCESS"
    assert len(states) > 50
    t = np.array([s["t"] for s in states])
    assert np.all(np.diff(t) > 0)
    # the streamed final pose is the executor's
    assert abs(states[-1]["x"] - scene["goal"][0]) < 0.3 and abs(states[-1]["y"] - scene["goal"][1]) < 0.3


def test_pause_resume_and_obstacle(server):
    srv, base = server
    srv.sim.realtime, srv.sim.speed = True, 4.0
    st = Stream(base)
    post(base, "/api/run", {"scenario": "S03_perpendicular_reverse", "planner": "hybrid_astar",
                            "controller": "lqr", "plant": "kinematic"})
    assert st.wait(lambda: len(st.of("state")) > 20, 60)
    assert post(base, "/api/pause", {"paused": True})["paused"] is True
    time.sleep(0.3)
    n0 = len(st.of("state"))
    time.sleep(0.8)
    assert len(st.of("state")) == n0, "states kept arriving while paused"
    assert post(base, "/api/pause", {"paused": False})["paused"] is False
    assert post(base, "/api/obstacle", {"path_fraction": 0.5})["ok"]
    assert st.wait(lambda: st.of("done"), 120)
    st.close()
    ev = [m["event"]["type"] for m in st.of("event")]
    assert "obstacle_added" in ev
    assert len(st.of("state")) > n0
    # the dropped obstacle invalidates the plan -> the vehicle stops and replans; every
    # replan attempt is streamed, a successful one also as a new plan
    if "PLAN_INVALIDATED" in ev:
        replans = [m["event"] for m in st.of("event") if m["event"]["type"] == "replan"]
        assert replans, "replan attempt not streamed"
        assert sum(r["success"] for r in replans) == sum(1 for p in st.of("plan") if p.get("replan"))
    assert not post(base, "/api/obstacle", {})["ok"]          # nothing running any more


@pytest.mark.parametrize("plant", ["kinematic", "dynamic"])
def test_step_hook_does_not_change_execution(plant):
    sc = load_scenario("S04_angled_45")
    plan = plan_case(sc, "hybrid_astar", seed=sc.seed)
    a = execute(sc, plan.path, make_tracker("lqr", sc.vehicle), ExecConfig(plant=plant), seed=sc.seed)
    seen = []
    b = execute(sc, plan.path, make_tracker("lqr", sc.vehicle), ExecConfig(plant=plant), seed=sc.seed,
                on_step=lambda s: seen.append(s["t"]))
    assert len(seen) == len(a.log["t"])
    for k in ("x", "y", "yaw", "v", "delta"):
        assert np.array_equal(a.log[k], b.log[k])
    assert a.metrics["outcome"] == b.metrics["outcome"]


def test_comparison_mode_runs_two_vehicles(server):
    """Same plan, two execution models: both vehicles are streamed and finish."""
    srv, base = server
    srv.sim.realtime = False
    st = Stream(base)
    assert st.wait(lambda: st.of("hello"), 10)
    assert post(base, "/api/run", {"scenario": "S04_angled_45", "planner": "hybrid_astar", "controller": "lqr",
                                   "plant": "kinematic", "compare": {"planner": "hybrid_astar",
                                                                     "controller": "lqr", "plant": "dynamic"}})["ok"]
    assert st.wait(lambda: {m.get("car") for m in st.of("done")} >= {"a", "b"}, 180), "both runs must finish"
    st.close()
    scene = st.of("scene")[-1]
    assert scene["compare"]["a"]["plant"] == "kinematic" and scene["compare"]["b"]["plant"] == "dynamic"
    assert len([p for p in st.of("plan") if not p.get("replan")]) == 1      # one shared plan
    sa = [s for s in st.of("state") if s["car"] == "a"]
    sb = [s for s in st.of("state") if s["car"] == "b"]
    assert len(sa) > 50 and len(sb) > 50
    done = {m["car"]: m for m in st.of("done")}
    assert done["a"]["outcome"] == "SUCCESS"
    # the ideal kinematic run reproduces the plan; the dynamic plant deviates from it
    assert done["b"]["metrics"]["cte_max"] > done["a"]["metrics"]["cte_max"]


def test_pedestrian_command_is_mirrored_to_the_second_vehicle(server):
    srv, base = server
    srv.sim.realtime, srv.sim.speed = True, 4.0
    st = Stream(base)
    post(base, "/api/run", {"scenario": "S03_perpendicular_reverse", "planner": "hybrid_astar",
                            "controller": "lqr", "plant": "kinematic",
                            "compare": {"planner": "hybrid_astar", "controller": "stanley", "plant": "kinematic"}})
    assert st.wait(lambda: len([s for s in st.of("state") if s["car"] == "a"]) > 20, 60)
    assert post(base, "/api/pedestrian", {"ahead": 5.0})["ok"]
    assert st.wait(lambda: {m.get("car") for m in st.of("done")} >= {"a", "b"}, 180)
    st.close()
    appeared = [m for m in st.of("event") if m["event"]["type"] == "mover_appeared"]
    assert {m["car"] for m in appeared} == {"a", "b"}
    ea, eb = (next(m["event"] for m in appeared if m["car"] == c) for c in ("a", "b"))
    assert ea["from"] == eb["from"] and ea["to"] == eb["to"]               # the same pedestrian
    assert any(s.get("movers") for s in st.of("state"))
    assert not post(base, "/api/pedestrian", {})["ok"]                      # nothing running any more
