"""Closed-loop execution of a plan on a plant (dynamic or ideal kinematic).

Loop at ``ctrl_dt``: measure (optionally noisy) -> project on the current
constant-gear segment -> speed profile -> steering controller -> plant.
At every cusp the vehicle stops; if standstill steering is possible it waits
until the wheels reach the steering angle needed by the next segment.
A monitor checks for collisions, tracking divergence, timeouts, and - when the
world changes (events) - whether the remaining plan became invalid, in which
case the vehicle stops and the planner is called again from the current pose.

An optional ``on_step`` callback receives the state after every control step
(used by the live 3D viewer to stream the run). It may return a list of new
world events (e.g. an obstacle dropped by the user) which are processed like
scenario events from the next step on, and it may raise to abort the run.
Without a callback the loop is unchanged.

Optional extensions (all off unless the scenario asks for them):
* moving obstacles (``moving_obstacle`` events, e.g. a pedestrian crossing the
  aisle; given by ``from``/``to`` or, without them, placed across the remaining
  plan ``ahead`` metres in front of the vehicle when the event fires; ``loop``
  makes it walk back and forth): if one is - or within ``yield_predict_s`` seconds will be - within
  ``yield_margin`` of the area the vehicle will cover on the next
  ``yield_lookahead`` metres of the plan, the vehicle stops, waits
  until the way has been clear for ``yield_clear_s`` and then continues on the
  same plan (stop - wait - go). A pedestrian never walks into the car: it waits
  while the car's body is in its way, and the car then only waits for it if it
  stands right in its path (otherwise both would wait for each other). A
  collision therefore means that the vehicle drove into the pedestrian.
  The vehicle knows the walkers' positions directly (their detection is out of
  scope; the lidar sees only static obstacles);
* sensor degradation (``noise``): besides Gaussian pose noise, a measurement
  delay ``delay_s`` and a ``dropout`` probability (a lost measurement is replaced
  by the previous one).
"""
from __future__ import annotations

import time
from collections import deque
from dataclasses import dataclass, field

import numpy as np

from ..collision.checker import CollisionChecker
from ..controllers.reference import SegmentRef, SpeedProfile
from ..controllers.trackers import Tracker
from ..geometry.angles import wrap_to_pi
from ..geometry.path import Path
from ..planners.base import Failure, PlanningProblem
from ..sim.scenario import Scenario, rect
from shapely.geometry import Polygon as ShPolygon
from shapely.ops import unary_union

from ..collision.footprint import footprint_polygon
from ..sensors.lidar import Lidar2D, LidarConfig, ObstacleMapper
from ..vehicle.plant import DynamicPlant, KinematicPlant, PlantConfig


@dataclass
class ExecConfig:
    ctrl_dt: float = 0.05
    plant: str = "dynamic"              # dynamic | kinematic
    cruise: float = 1.0
    cte_abort: float = 1.0
    cusp_steer_tol: float = 0.05
    cusp_wait_max: float = 4.0
    time_factor: float = 6.0            # timeout = time_factor * length / cruise + 30 s
    replan: bool = True
    replan_time_limit: float = 20.0
    log_clearance_every: int = 2
    # "oracle": world changes are known instantly; "lidar": they must be detected by the
    # simulated 2D lidar first. None -> scenario setting (default oracle).
    perception: str | None = None
    # planned speed (paths that carry one): look-ahead [m] and floor [m/s] of the cap
    vplan_lookahead: float = 0.0
    vplan_floor: float = 0.05
    lidar_range: float | None = None
    # moving obstacles: stop - wait - go
    yield_to_movers: bool = True
    yield_lookahead: float = 3.0        # [m] of the remaining plan that must be free
    yield_margin: float = 0.5           # [m] safety distance to a moving obstacle
    yield_clear_s: float = 1.0          # [s] the way must stay free before moving on
    yield_predict_s: float = 2.0        # [s] a moving obstacle is assumed to keep walking this long


@dataclass
class ExecResult:
    success: bool
    reason: str | None
    log: dict
    metrics: dict
    events: list = field(default_factory=list)
    paths: list = field(default_factory=list)   # executed plans (index 0 = original)


def _make_plant(sc: Scenario, cfg: ExecConfig, pose):
    if cfg.plant == "kinematic":
        return KinematicPlant(sc.vehicle, pose)
    return DynamicPlant(sc.vehicle, pose, PlantConfig.from_dict(sc.plant))


def execute(sc: Scenario, path: Path, tracker: Tracker, cfg: ExecConfig | None = None,
            seed: int | None = None, planner=None, margin: float = 0.1,
            checker: CollisionChecker | None = None, on_step=None) -> ExecResult:
    cfg = cfg or ExecConfig()
    rng = np.random.default_rng(sc.seed if seed is None else seed)
    v = sc.vehicle
    # true world (physics, collisions, metrics) vs. known map (monitor + replanning)
    world = checker or CollisionChecker([o.copy() for o in sc.obstacles], sc.bounds, v)
    known = CollisionChecker([o.copy() for o in sc.obstacles], sc.bounds, v)
    perception = cfg.perception or getattr(sc, "perception", "oracle") or "oracle"
    lidar = mapper = None
    scans: list[dict] = []
    if perception == "lidar":
        lcfg = LidarConfig(**{**getattr(sc, "lidar", {}), **({"max_range": cfg.lidar_range} if cfg.lidar_range else {})})
        lidar, mapper = Lidar2D(v, lcfg), ObstacleMapper(lcfg)
        scan_every = max(int(round(1.0 / (lcfg.rate_hz * cfg.ctrl_dt))), 1)
    plant = _make_plant(sc, cfg, path.poses[0])
    speed_scale = float(sc.plant.get("speed_scale", 1.0))
    profile = SpeedProfile(cruise=cfg.cruise * speed_scale)
    noise_pos = float(sc.noise.get("pos_std", 0.0))
    noise_yaw = np.deg2rad(float(sc.noise.get("yaw_std_deg", 0.0)))
    n_meas_delay = max(int(round(float(sc.noise.get("delay_s", 0.0)) / cfg.ctrl_dt)), 0)
    dropout = float(sc.noise.get("dropout", 0.0))
    meas_buf: deque = deque(maxlen=n_meas_delay + 1)
    meas_prev = None
    events = [dict(e) for e in sc.events if e.get("type") != "moving_obstacle"]
    movers = [dict(e) for e in sc.events if e.get("type") == "moving_obstacle"]
    mover_log: list[list] = []
    clear_t = 0.0
    yield_stops, yield_wait = 0, 0.0
    hit_pedestrian = False
    log = {k: [] for k in ("t", "x", "y", "yaw", "v", "delta", "delta_cmd", "v_cmd", "seg", "gear",
                           "cte", "yaw_err", "clearance", "slip", "blend", "phase")}
    ev_log: list[dict] = []
    paths = [path]
    segments = [SegmentRef(s) for s in path.segments()]
    t = 0.0
    seg_i = 0
    phase = "track"
    wait_t = 0.0
    timeout = cfg.time_factor * path.length / max(profile.cruise, 0.1) + 30.0
    delta_cmd = 0.0
    reason = None
    step = 0
    replans = 0
    stall_t = 0.0
    wall0 = time.perf_counter()
    n_ev_sent = n_scan_sent = n_path_sent = 0

    while True:
        pose_true = plant.rear_pose
        meas = pose_true + np.array([rng.normal(0, noise_pos), rng.normal(0, noise_pos),
                                     rng.normal(0, noise_yaw)]) if (noise_pos or noise_yaw) else pose_true
        if n_meas_delay:                 # the controller sees the pose of n steps ago
            meas_buf.append(meas)
            meas = meas_buf[0]
        if dropout and meas_prev is not None and rng.random() < dropout:
            meas = meas_prev             # measurement lost: keep the previous one
        meas_prev = meas
        # ------------------------------------------------ world events
        for e in events:
            if not e.get("_done") and t >= e["time"]:
                e["_done"] = True
                poly = _event_obstacle(e, segments, seg_i, pose_true, v)
                if poly is not None:
                    world.add_obstacle(poly)
                    ev_log.append({"t": round(t, 2), "type": "obstacle_added", "polygon": poly.tolist()})
                    if perception == "oracle":
                        known.add_obstacle(poly)
                        if _check_plan(known, segments, seg_i, t, ev_log) and phase != "stop_for_replan":
                            phase = "stop_for_replan"
        # ------------------------------------------------ perception (lidar)
        if lidar is not None and step % scan_every == 0:
            _, pts = lidar.scan(pose_true, world.polygons, world.bounds, rng)
            scans.append({"t": round(t, 2), "origin": lidar.origin(pose_true).tolist(),
                          "points": np.round(pts, 3).tolist()})
            new_polys = mapper.polygons(pts, known)
            for poly in new_polys:
                known.add_obstacle(poly)
                dist = float(np.min(np.hypot(poly[:, 0] - pose_true[0], poly[:, 1] - pose_true[1])))
                ev_log.append({"t": round(t, 2), "type": "obstacle_detected", "polygon": poly.tolist(),
                               "distance_m": round(dist, 2)})
            if new_polys and _check_plan(known, segments, seg_i, t, ev_log) and phase != "stop_for_replan":
                phase = "stop_for_replan"
        # ------------------------------------------------ moving obstacles
        for m in movers:
            if "from" not in m and t >= float(m.get("time", 0.0)):
                _place_crossing(m, segments, seg_i, pose_true, v, world.bounds)
            if not m.get("_shown") and "from" in m and t >= float(m.get("time", 0.0)):
                m["_shown"] = True
                ev_log.append({"t": round(t, 2), "type": "mover_appeared", "from": list(m["from"]),
                               "to": list(m["to"]), "speed": float(m.get("speed", 1.0)),
                               "size": float(m.get("size", 0.5)), "loop": bool(m.get("loop", False))})
        active = [m for m in movers if mover_polygon(m, t) is not None]
        mover_polys = [mover_polygon(m, t) for m in active]
        # zones the car must keep clear of: where each walker is and will be within yield_predict_s
        # (a walker that is waiting for the car only blocks it if it stands right in its path)
        zones = [_mover_zone(m, 0.0, 0.0) if m.get("_waiting") else
                 _mover_zone(m, cfg.yield_predict_s, cfg.yield_margin) for m in active]
        if movers:
            mover_log.append([q.round(3).tolist() for q in mover_polys])
        blocked = bool(mover_polys) and cfg.yield_to_movers and phase in ("track", "yield") and \
            _path_blocked(segments, seg_i, zones, v, cfg.yield_lookahead)
        # ------------------------------------------------ collision / safety
        hit_static = bool(world.in_collision(pose_true, 0.0)[0])
        if hit_static or _hits_mover(pose_true, v, mover_polys):
            reason = Failure.COLLISION_DURING_EXECUTION.value
            hit_pedestrian = not hit_static
            ev_log.append({"t": round(t, 2), "type": reason, "pose": pose_true.tolist(),
                           "object": "pedestrian" if hit_pedestrian else "obstacle"})
            break
        if t > timeout:
            reason = Failure.EXECUTION_TIMEOUT.value
            break
        ref = segments[seg_i]
        pr = ref.project(meas)
        if abs(pr.cte) > cfg.cte_abort and phase == "track":
            reason = Failure.TRACKING_DIVERGED.value
            ev_log.append({"t": round(t, 2), "type": reason, "cte": pr.cte})
            break
        # ------------------------------------------------ phase logic
        v_cmd = 0.0
        if phase == "track" and blocked:
            phase, clear_t = "yield", 0.0
            yield_stops += 1
            ev_log.append({"t": round(t, 2), "type": "yield_stop"})
        if phase == "yield":
            yield_wait += cfg.ctrl_dt
            clear_t = 0.0 if blocked else clear_t + cfg.ctrl_dt
            if clear_t >= cfg.yield_clear_s:
                phase = "track"
                ev_log.append({"t": round(t, 2), "type": "yield_resume"})
        if phase == "track":
            vr = profile.speed(pr.s, ref.length)
            vp = ref.vplan_at(pr.s + cfg.vplan_lookahead)
            if vp is not None:          # planned timing (TrajOpt): do not drive faster than planned
                vr = min(vr, max(vp, cfg.vplan_floor))
            stalled = pr.remaining < 0.12 and abs(plant.v) < 0.03 and stall_t > 1.0
            if pr.remaining <= 0.02 or stalled:
                phase = "stop"
            else:
                v_cmd = ref.gear * max(vr, 0.03)
                delta_cmd = tracker.steer(meas, plant.v, plant.delta, ref, pr, v_cmd, cfg.ctrl_dt)
            stall_t = stall_t + cfg.ctrl_dt if abs(plant.v) < 0.03 else 0.0
        if phase == "stop":
            v_cmd = 0.0
            if abs(plant.v) < 0.02:
                if seg_i == len(segments) - 1:
                    break
                seg_i += 1
                ev_log.append({"t": round(t, 2), "type": "cusp", "segment": seg_i})
                tracker.reset(segments[seg_i])
                phase, wait_t = "align", 0.0
                nxt = segments[seg_i]
                delta_cmd = float(np.clip(np.arctan(v.wheelbase * nxt.kappa[0]), -v.max_steer, v.max_steer))
        if phase == "align":
            v_cmd = 0.0
            wait_t += cfg.ctrl_dt
            standstill = cfg.plant == "kinematic" or PlantConfig.from_dict(sc.plant).standstill_steering
            if not standstill or abs(plant.delta - delta_cmd) < cfg.cusp_steer_tol or wait_t > cfg.cusp_wait_max:
                phase = "track"
        if phase == "stop_for_replan":
            v_cmd = 0.0
            if abs(plant.v) < 0.02:
                if not (cfg.replan and planner is not None):
                    reason = Failure.PLAN_INVALIDATED.value
                    break
                pb = PlanningProblem(known, v, plant.rear_pose, sc.goal, margin=margin,
                                     time_limit=cfg.replan_time_limit, seed=int(rng.integers(1 << 30)))
                r = planner.plan(pb)
                replans += 1
                ev_log.append({"t": round(t, 2), "type": "replan", "success": r.success, "reason": r.reason,
                               "plan_time_s": round(r.plan_time, 3)})
                if not r.success:
                    reason = Failure.PLAN_INVALIDATED.value
                    break
                paths.append(r.path)
                segments = [SegmentRef(s) for s in r.path.segments()]
                seg_i = 0
                tracker.reset(segments[0])
                timeout = t + cfg.time_factor * r.path.length / max(profile.cruise, 0.1) + 30.0
                phase, wait_t = "align", 0.0
                delta_cmd = float(np.clip(np.arctan(v.wheelbase * segments[0].kappa[0]), -v.max_steer, v.max_steer))
        # ------------------------------------------------ log + step
        log["t"].append(t); log["x"].append(pose_true[0]); log["y"].append(pose_true[1])
        log["yaw"].append(pose_true[2]); log["v"].append(plant.v); log["delta"].append(plant.delta)
        log["delta_cmd"].append(delta_cmd); log["v_cmd"].append(v_cmd); log["seg"].append(seg_i)
        log["gear"].append(segments[seg_i].gear); log["cte"].append(pr.cte); log["yaw_err"].append(pr.yaw_err)
        log["clearance"].append(world.clearance(pose_true) if step % cfg.log_clearance_every == 0 else np.nan)
        log["slip"].append(plant.lateral_slip); log["blend"].append(getattr(plant, "blend", 0.0))
        log["phase"].append(phase)
        if on_step is not None:
            new = on_step({
                "t": round(t, 3), "x": float(pose_true[0]), "y": float(pose_true[1]), "yaw": float(pose_true[2]),
                "v": plant.v, "delta": plant.delta, "delta_cmd": float(delta_cmd), "v_cmd": float(v_cmd),
                "gear": int(segments[seg_i].gear), "cte": float(pr.cte), "phase": phase, "segment": seg_i,
                "replans": replans, "events": ev_log[n_ev_sent:], "movers": [q.tolist() for q in mover_polys], "scan": scans[-1] if len(scans) > n_scan_sent else None,
                "new_paths": paths[n_path_sent:]})
            n_ev_sent, n_scan_sent, n_path_sent = len(ev_log), len(scans), len(paths)
            for e in new or []:
                (movers if e.get("type") == "moving_obstacle" else events).append(dict(e))
        plant.step(v_cmd, delta_cmd, cfg.ctrl_dt)
        if movers:
            _advance_movers(movers, t, cfg.ctrl_dt, footprint_polygon(plant.rear_pose, v))
        t += cfg.ctrl_dt
        step += 1

    final = plant.rear_pose
    log = {k: (np.asarray(val) if k != "phase" else val) for k, val in log.items()}
    pos_err = float(np.hypot(final[0] - sc.goal[0], final[1] - sc.goal[1]))
    yaw_err = float(abs(wrap_to_pi(final[2] - sc.goal[2])))
    if reason is None:
        if pos_err > sc.tolerance["pos"] or np.rad2deg(yaw_err) > sc.tolerance["yaw_deg"]:
            reason = Failure.GOAL_TOLERANCE_NOT_MET.value
    metrics = compute_metrics(log, v, pos_err, yaw_err, world, final)
    if movers:
        metrics.update(yield_stops=yield_stops, yield_wait_s=round(yield_wait, 2), hit_pedestrian=int(hit_pedestrian))
    metrics.update(replans=replans, exec_wall_s=round(time.perf_counter() - wall0, 3),
                   outcome="SUCCESS" if reason is None else reason)
    first_added = next((e["t"] for e in ev_log if e["type"] == "obstacle_added"), None)
    first_det = next((e for e in ev_log if e["type"] == "obstacle_detected"), None)
    metrics.update(perception=perception,
                   lidar_range=(lidar.cfg.max_range if lidar is not None else np.nan),
                   detection_delay_s=round(first_det["t"] - first_added, 2) if (first_det and first_added is not None) else np.nan,
                   detection_distance_m=first_det["distance_m"] if first_det else np.nan)
    res = ExecResult(reason is None, reason, log, metrics, ev_log, paths)
    res.scans = scans
    res.movers = movers
    res.mover_log = mover_log           # per logged step: polygons of the moving obstacles
    return res


def compute_metrics(log, v, pos_err, yaw_err, world, final) -> dict:
    t = log["t"]
    dt = np.diff(t, append=t[-1] + (t[1] - t[0] if len(t) > 1 else 0.05)) if len(t) else np.array([])
    tracking = np.array([p == "track" for p in log["phase"]]) if len(t) else np.array([], bool)
    cte = np.abs(log["cte"][tracking]) if tracking.any() else np.array([0.0])
    yerr = np.abs(log["yaw_err"][tracking]) if tracking.any() else np.array([0.0])
    d = log["delta"]
    dd = np.abs(np.diff(d)) if len(d) > 1 else np.array([0.0])
    clr = log["clearance"][~np.isnan(log["clearance"])] if len(t) else np.array([np.nan])
    try:
        clr = np.append(clr, world.clearance(final))
    except Exception:  # pragma: no cover
        pass
    gear = log["gear"]
    moving = np.abs(log["v"]) > 0.02
    g_moving = gear[moving] if len(gear) else gear
    sat = np.abs(d) >= v.max_steer - 1e-3
    steer_rate = np.abs(np.diff(d)) / np.maximum(np.diff(t), 1e-9) if len(d) > 1 else np.array([0.0])
    return {
        "pos_err": round(pos_err, 4),
        "yaw_err_deg": round(float(np.rad2deg(yaw_err)), 3),
        "cte_mean": round(float(cte.mean()), 4),
        "cte_max": round(float(cte.max()), 4),
        "yaw_track_err_mean_deg": round(float(np.rad2deg(yerr.mean())), 3),
        "exec_duration_s": round(float(t[-1]) if len(t) else 0.0, 2),
        "driven_length": round(float(np.sum(np.hypot(np.diff(log["x"]), np.diff(log["y"])))), 3),
        "exec_direction_changes": int(np.count_nonzero(np.diff(g_moving) != 0)) if len(g_moving) else 0,
        "steer_effort": round(float(dd.sum()), 4),
        "steer_sq_integral": round(float(np.sum(d ** 2 * dt)), 4),
        "steer_sat_ratio": round(float(sat.mean()) if len(d) else 0.0, 4),
        "steer_rate_sat_ratio": round(float(np.mean(steer_rate >= v.max_steer_rate * 0.98)), 4),
        "min_clearance": round(float(np.min(clr)), 4) if len(clr) else float("nan"),
        "clearance_p5": round(float(np.percentile(clr, 5)), 4) if len(clr) else float("nan"),
        "max_rear_slip": round(float(np.max(np.abs(log["slip"]))) if len(t) else 0.0, 4),
    }


def _mover_square(m: dict, s: float) -> np.ndarray:
    p0, p1 = np.asarray(m["from"], float), np.asarray(m["to"], float)
    length = max(float(np.hypot(*(p1 - p0))), 1e-6)
    if m.get("loop"):                       # back and forth: from -> to -> from -> ...
        s = s % (2 * length)
        s = 2 * length - s if s > length else s
    c = p0 + min(s / length, 1.0) * (p1 - p0)
    size = float(m.get("size", 0.5))
    return rect(c[0], c[1], size, size, 0.0)


def mover_polygon(m: dict, t: float) -> np.ndarray | None:
    """Footprint of a moving obstacle (a square of side ``size``) at time t, or None
    while it is not in the scene. It appears at ``from`` at time ``time``, walks
    towards ``to`` at ``speed`` and leaves the scene there; ``m['_s']`` holds the
    distance walked so far. With ``loop`` it walks back and forth and never leaves."""
    if "from" not in m or t < float(m.get("time", 0.0)):
        return None
    length = float(np.hypot(*(np.asarray(m["to"], float) - np.asarray(m["from"], float))))
    if not m.get("loop") and m.get("_s", 0.0) >= length:
        return None
    return _mover_square(m, m.get("_s", 0.0))


def _advance_movers(movers, t, dt, car) -> None:
    """Walk every active moving obstacle one step; it waits while the car's body
    (shapely polygon ``car``) is in its way."""
    for m in movers:
        if mover_polygon(m, t) is None:
            continue
        s_new = m.get("_s", 0.0) + float(m.get("speed", 1.0)) * dt
        m["_waiting"] = bool(car.intersects(ShPolygon(_mover_square(m, s_new)).buffer(0.1)))
        if not m["_waiting"]:
            m["_s"] = s_new


def _place_crossing(m: dict, segments, seg_i, pose, vehicle, bounds, min_gap: float = 1.5) -> None:
    """Give a moving obstacle without ``from``/``to`` a straight crossing of the
    remaining plan: perpendicular to it, ``ahead`` metres (default 5) along it in
    front of the vehicle (at least ``min_gap`` from its body), ``cross`` metres
    (default 3) to each side, clipped to the map."""
    rem = _remaining_poses(segments, seg_i)
    s = np.r_[0.0, np.cumsum(np.hypot(np.diff(rem[:, 0]), np.diff(rem[:, 1])))]
    car = footprint_polygon(pose, vehicle)
    k = int(min(np.searchsorted(s, float(m.get("ahead", 5.0))), len(rem) - 1))
    while k < len(rem) - 1 and car.distance(ShPolygon(rect(rem[k, 0], rem[k, 1], 0.5, 0.5))) < min_gap:
        k += 1
    x, y, yaw = rem[k]
    n = np.array([-np.sin(yaw), np.cos(yaw)]) * float(m.get("cross", 3.0))
    lo, hi = np.array(bounds[:2]) + 0.3, np.array(bounds[2:]) - 0.3
    m["from"] = np.clip([x + n[0], y + n[1]], lo, hi).round(3).tolist()
    m["to"] = np.clip([x - n[0], y - n[1]], lo, hi).round(3).tolist()
    m["time"] = float(m.get("time", 0.0))


def _hits_mover(pose, vehicle, mover_polys) -> bool:
    if not mover_polys:
        return False
    car = footprint_polygon(pose, vehicle)
    return any(car.intersects(ShPolygon(q)) for q in mover_polys)


def _mover_zone(m: dict, predict_s: float, margin: float):
    """Area (shapely) covered by a moving obstacle now and while it walks on for
    ``predict_s`` seconds, inflated by ``margin``."""
    s0 = m.get("_s", 0.0)
    now = ShPolygon(_mover_square(m, s0))
    if predict_s > 0:
        now = now.union(ShPolygon(_mover_square(m, s0 + float(m.get("speed", 1.0)) * predict_s))).convex_hull
    return now.buffer(margin) if margin > 0 else now


def _path_blocked(segments, seg_i, zones, vehicle, lookahead) -> bool:
    """True if a zone of a moving obstacle (see ``_mover_zone``) overlaps the area that the vehicle
    will newly cover on the next ``lookahead`` metres of the remaining plan (the
    swept footprints minus the current one: a pedestrian beside the car is not in
    its way, one in front of it is)."""
    rem = _remaining_poses(segments, seg_i)
    s = np.r_[0.0, np.cumsum(np.hypot(np.diff(rem[:, 0]), np.diff(rem[:, 1])))]
    rem = rem[s <= lookahead]
    poses = rem[:: max(len(rem) // 12, 1)].tolist() + [rem[-1].tolist()]
    swept = unary_union([footprint_polygon(q, vehicle) for q in poses])
    ahead = swept.difference(footprint_polygon(rem[0], vehicle))
    return any(ahead.intersects(z) for z in zones)


def _check_plan(known, segments, seg_i, t, ev_log) -> bool:
    """True if the remaining plan collides with the known map (plan invalidated)."""
    rem = _remaining_poses(segments, seg_i)
    hit, k = known.path_in_collision(rem, 0.0)
    if hit:
        ev_log.append({"t": round(t, 2), "type": Failure.PLAN_INVALIDATED.value, "at": rem[k].tolist()})
    return hit


def _remaining_poses(segments, seg_i):
    out = []
    for k, s in enumerate(segments[seg_i:]):
        i0 = s._last if k == 0 else 0
        out.append(np.column_stack([s.x[i0:], s.y[i0:], s.yaw[i0:]]))
    return np.vstack(out)


def _event_obstacle(e, segments, seg_i, pose, vehicle=None, min_gap: float = 1.0):
    """Place an obstacle on the remaining path at ``path_fraction`` of it. The
    first candidate at/after that fraction whose obstacle keeps ``min_gap`` from
    the vehicle's current footprint is used, so the obstacle never spawns on
    top of (or touching) the car."""
    if e.get("type") != "obstacle_on_path":
        return np.asarray(e["polygon"], float) if "polygon" in e else None
    rem = _remaining_poses(segments, seg_i)
    if len(rem) < 10:
        return None
    size = float(e.get("size", 0.5))
    lat = float(e.get("lateral", 0.0))
    k0 = int(np.clip(e.get("path_fraction", 0.5) * len(rem), 0, len(rem) - 1))
    car = footprint_polygon(pose, vehicle) if vehicle is not None else None
    for k in range(k0, len(rem)):
        x, y, yaw = rem[k]
        cx, cy = x - lat * np.sin(yaw), y + lat * np.cos(yaw)
        poly = rect(cx, cy, size, size, 0.0)
        if car is None or car.distance(ShPolygon(poly)) >= min_gap:
            return poly
    return None
