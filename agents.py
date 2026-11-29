import heapq
import time
from dataclasses import dataclass
from typing import Dict, List,Optional,Set,Tuple

from environment import Coord, DynamicGridEnvironment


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


def manhattan_distance(a:Coord, b:Coord) -> int:
    return abs(a[0] - b[0]) + abs(a[1] - b[1])

def astar_search(
    env: DynamicGridEnvironment,
    start: Coord,
    goal: Coord,
    blocked_dynamic:Set[Coord],
) -> Tuple[Optional[List[Coord]],int,float]:
    """Standard 4-directional A* search using Manhattan distance heuristic."""
    t0 = time.perf_counter()
    open_heap: List[Tuple[int,int,Coord]] = []
    counter=0
    heapq.heappush(open_heap,(manhattan_distance(start, goal),counter, start))

    came_from: Dict[Coord,Coord] = {}
    g_score: Dict[Coord,int] ={start: 0}
    closed_set: Set[Coord] = set()
    nodes_expanded = 0

    while open_heap:
        _, _, current =heapq.heappop(open_heap)

        if current in closed_set:
            continue
        closed_set.add(current)
        nodes_expanded += 1

        if current==goal:
            path = [current]
            while current in came_from:
                current = came_from[current]
                path.append(current)
            path.reverse()
            elapsed_ms = (time.perf_counter() - t0) * 1000.0
            return path, nodes_expanded, elapsed_ms

        for neighbor in env.get_neighbors(current):
            if neighbor in env.non_moving_walls or neighbor in blocked_dynamic:
                continue
            if neighbor in closed_set:
                continue

            tentative_g = g_score[current]+1
            if tentative_g < g_score.get(neighbor,float("inf")):
                came_from[neighbor] = current
                g_score[neighbor] =tentative_g
                f_score =tentative_g + manhattan_distance(neighbor,goal)
                counter+= 1
                heapq.heappush(open_heap,(f_score, counter, neighbor))

    elapsed_ms =(time.perf_counter()-t0) * 1000.0
    return None,nodes_expanded, elapsed_ms
