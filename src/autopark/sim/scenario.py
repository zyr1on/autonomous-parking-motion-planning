"""Parametric parking scenarios.

Layouts are generated from a few physical parameters (gap length, slot width,
aisle width, slot angle, ...) so that the GUI and the experiments can sweep them.
Coordinates: metres, x along the aisle/road, y away from the curb/slot row.
Poses are rear-axle poses (x, y, yaw).
"""
from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path as FsPath

import numpy as np
import yaml

from ..vehicle.params import VehicleParams, get_profile

PARKED_LEN = 4.6
PARKED_WID = 1.85
SCENARIO_DIR = FsPath(__file__).resolve().parents[3] / "simulation" / "scenarios"


def rect(cx: float, cy: float, length: float, width: float, yaw: float = 0.0) -> np.ndarray:
    """Oriented rectangle centred at (cx, cy) with its long side along yaw."""
    c, s = np.cos(yaw), np.sin(yaw)
    loc = np.array([[-length / 2, -width / 2], [length / 2, -width / 2],
                    [length / 2, width / 2], [-length / 2, width / 2]])
    return loc @ np.array([[c, s], [-s, c]]) + np.array([cx, cy])


def rear_axle_from_center(cx: float, cy: float, yaw: float, v: VehicleParams) -> np.ndarray:
    d = v.length / 2 - v.rear_overhang
    return np.array([cx - d * np.cos(yaw), cy - d * np.sin(yaw), yaw])


@dataclass
class Scenario:
    name: str
    description: str
    layout: dict
    bounds: tuple[float, float, float, float]
    obstacles: list[np.ndarray]
    start: np.ndarray
    goal: np.ndarray
    vehicle: VehicleParams
    plant: dict = field(default_factory=dict)
    noise: dict = field(default_factory=dict)
    events: list[dict] = field(default_factory=list)
    tolerance: dict = field(default_factory=lambda: {"pos": 0.25, "yaw_deg": 5.0})
    seed: int = 0
    planner: dict = field(default_factory=dict)
    expect: dict = field(default_factory=dict)
    labels: list[dict] = field(default_factory=list)   # painted slot outlines (visual only)
    start_jitter: dict = field(default_factory=dict)
    perception: str = "oracle"          # oracle | lidar (how world changes become known)
    lidar: dict = field(default_factory=dict)   # LidarConfig overrides (e.g. degraded sensor)

    def to_dict(self) -> dict:
        return {"name": self.name, "description": self.description, "layout": self.layout,
                "bounds": list(self.bounds), "obstacles": [o.tolist() for o in self.obstacles],
                "start": self.start.tolist(), "goal": self.goal.tolist(),
                "vehicle": self.vehicle.name, "plant": self.plant, "noise": self.noise,
                "events": self.events, "tolerance": self.tolerance, "seed": self.seed,
                "labels": [{"poly": np.asarray(l["poly"]).tolist()} for l in self.labels]}


# ----------------------------------------------------------------- layouts
def build_parallel(v: VehicleParams, gap_length: float | None = None, gap_factor: float = 1.6,
                   lane_width: float = 3.5, curb_offset: float = 0.25,
                   start_dx: float = 1.0, start_lateral: float = 1.0, goal_dx: float = 0.0,
                   goal_yaw_deg: float = 0.0) -> dict:
    G = gap_length if gap_length is not None else gap_factor * v.length
    x_gap0 = 6.0
    x_gap1 = x_gap0 + G
    yc = curb_offset + PARKED_WID / 2
    obstacles = [rect(x_gap0 - 0.0 - PARKED_LEN / 2, yc, PARKED_LEN, PARKED_WID),
                 rect(x_gap1 + PARKED_LEN / 2, yc, PARKED_LEN, PARKED_WID)]
    row_top = curb_offset + PARKED_WID
    ymax = row_top + lane_width
    xmax = x_gap1 + PARKED_LEN + 9.0
    bounds = (x_gap0 - PARKED_LEN - 1.0, 0.0, xmax, ymax)
    gyaw = np.deg2rad(goal_yaw_deg)
    goal_center_y = curb_offset + v.width / 2 + 0.05
    goal = rear_axle_from_center((x_gap0 + x_gap1) / 2 + goal_dx, goal_center_y, gyaw, v)
    start_rear_x = x_gap1 + start_dx + v.rear_overhang
    start = np.array([start_rear_x, row_top + start_lateral + v.width / 2, 0.0])
    slot = rect((x_gap0 + x_gap1) / 2, yc, G, PARKED_WID)
    return dict(bounds=bounds, obstacles=obstacles, start=start, goal=goal, labels=[{"poly": slot}])


def build_slot_row(v: VehicleParams, angle_deg: float = 90.0, slot_width: float = 2.6,
                   slot_depth: float = 5.0, aisle_width: float = 6.0, entry: str = "reverse",
                   n_neighbors: int = 2, start_dx: float = -6.0, start_yaw_deg: float = 0.0,
                   goal_depth_offset: float = 0.0, goal_yaw_offset_deg: float = 0.0,
                   empty_sides: tuple[int, ...] = ()) -> dict:
    """Row of slots inclined by angle_deg w.r.t. the aisle (90 = perpendicular)."""
    a = np.deg2rad(angle_deg)
    u = np.array([np.cos(a), -np.sin(a)])          # into the slot
    pitch = slot_width / np.sin(a)                 # spacing along the aisle
    y0 = slot_depth * np.sin(a) + abs(slot_width / 2 * np.cos(a)) + 0.3
    obstacles, labels = [], []
    yaw_in = np.arctan2(u[1], u[0])
    for k in range(-n_neighbors, n_neighbors + 1):
        E = np.array([k * pitch, y0])
        c = E + (slot_depth / 2) * u
        labels.append({"poly": rect(c[0], c[1], slot_depth, slot_width, yaw_in)})
        if k == 0 or k in empty_sides:
            continue
        obstacles.append(rect(c[0], c[1], PARKED_LEN, PARKED_WID, yaw_in))
    c0 = np.array([0.0, y0]) + (slot_depth / 2 + goal_depth_offset) * u
    gyaw = (yaw_in if entry == "forward" else yaw_in + np.pi) + np.deg2rad(goal_yaw_offset_deg)
    gyaw = float(np.arctan2(np.sin(gyaw), np.cos(gyaw)))
    goal = rear_axle_from_center(c0[0], c0[1], gyaw, v)
    ymax = y0 + aisle_width
    half = (n_neighbors + 0.5) * pitch + 9.0
    bounds = (-half, 0.0, half, ymax)
    start = np.array([start_dx, y0 + aisle_width / 2, np.deg2rad(start_yaw_deg)])
    return dict(bounds=bounds, obstacles=obstacles, start=start, goal=goal, labels=labels)


LAYOUTS = {"parallel": build_parallel, "slots": build_slot_row}


def build_scenario(cfg: dict) -> Scenario:
    v = get_profile(cfg.get("vehicle", "sedan"))
    if "vehicle_overrides" in cfg:
        v = v.with_(**cfg["vehicle_overrides"])
    layout = dict(cfg["layout"])
    kind = layout.pop("type")
    geo = LAYOUTS[kind](v, **layout)
    obstacles = list(geo["obstacles"]) + [np.asarray(o, float) for o in cfg.get("extra_obstacles", [])]
    start = geo["start"].astype(float)
    if "start" in cfg:      # absolute override [x, y, yaw_deg]
        sx, sy, syaw = cfg["start"]
        start = np.array([sx, sy, np.deg2rad(syaw)])
    return Scenario(name=cfg["name"], description=cfg.get("description", ""),
                    layout=cfg["layout"], bounds=tuple(geo["bounds"]), obstacles=obstacles,
                    start=start, goal=geo["goal"].astype(float), vehicle=v,
                    plant=cfg.get("plant", {}), noise=cfg.get("noise", {}),
                    events=cfg.get("events", []),
                    tolerance=cfg.get("tolerance", {"pos": 0.25, "yaw_deg": 5.0}),
                    seed=int(cfg.get("seed", 0)), planner=cfg.get("planner", {}),
                    expect=cfg.get("expect", {}), labels=geo.get("labels", []),
                    start_jitter=cfg.get("start_jitter", {}),
                    perception=cfg.get("perception", "oracle"), lidar=cfg.get("lidar", {}))


def load_scenario(name_or_path: str, **overrides) -> Scenario:
    p = FsPath(name_or_path)
    if not p.exists():
        matches = sorted(SCENARIO_DIR.glob(f"{name_or_path}*.yaml"))
        if not matches:
            raise FileNotFoundError(f"scenario '{name_or_path}' not found in {SCENARIO_DIR}")
        p = matches[0]
    cfg = yaml.safe_load(p.read_text(encoding="utf-8"))
    for k, val in overrides.items():
        if k == "layout":
            cfg["layout"].update(val)
        elif isinstance(val, dict) and isinstance(cfg.get(k), dict):
            cfg[k].update(val)
        else:
            cfg[k] = val
    return build_scenario(cfg)


def list_scenarios() -> list[str]:
    return [p.stem for p in sorted(SCENARIO_DIR.glob("S*.yaml"))]


def jitter_start(sc: Scenario, rng: np.random.Generator, pos_std: float = 0.5,
                 yaw_std_deg: float = 5.0) -> np.ndarray:
    return sc.start + np.array([rng.normal(0, pos_std), rng.normal(0, pos_std * 0.3),
                                np.deg2rad(rng.normal(0, yaw_std_deg))])
