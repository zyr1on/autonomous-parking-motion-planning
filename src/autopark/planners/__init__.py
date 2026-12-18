"""Motion planners. All planners use only the kinematic model (vehicle.params /
geometry); none of them imports the execution plant."""
from .base import Failure, PlanningProblem, PlanResult
from .hybrid_astar import HybridAStar, HybridAStarConfig
from .rrt_star import RRTStar, RRTStarConfig
from .state_lattice import StateLattice, StateLatticeConfig
from .trajopt import TrajOpt, TrajOptConfig

PLANNERS = {
    "hybrid_astar": HybridAStar,
    "state_lattice": StateLattice,
    "rrt_star": RRTStar,
    "trajopt": TrajOpt,
}

PLANNER_LABELS = {"hybrid_astar": "Hybrid A*", "state_lattice": "State Lattice",
                  "rrt_star": "RRT*", "trajopt": "TrajOpt (HA* warm start)"}


def make_planner(name: str):
    try:
        return PLANNERS[name]()
    except KeyError as exc:
        raise ValueError(f"unknown planner '{name}', choose from {list(PLANNERS)}") from exc
