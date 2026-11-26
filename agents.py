from dataclasses import dataclass

from environment import Coord


@dataclass
class SimulationResult:
    algorithm: str
    collision: bool
    success: bool
    timed_out: bool
    replans: int
    total_nodes_expanded: int
    steps_taken: int
    total_planning_time_ms: float


def manhattan_distance(a: Coord, b: Coord) -> int:
    return abs(a[0] - b[0]) + abs(a[1] - b[1])