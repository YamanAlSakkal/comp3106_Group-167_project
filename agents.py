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

def replanning(env: DynamicGridEnvironment, max_steps: Optional[int] = None) -> SimulationResult:
    #recalculates path whenever a moving obstacle blocks the agents path
    if max_steps is None:
        max_steps = env.size * env.size * 4

    agent_position = env.start
    total_nodes = 0
    total_time = 0.0
    replans = 0
    steps = 0

    #A* search from start
    perceived = env.get_perceived_obstacles(agent_position)
    path, nodes, plan_ms = astar_search(env, agent_position, env.goal, perceived)
    total_nodes += nodes
    total_time += plan_ms

    while agent_position != env.goal and steps < max_steps:
        perceived = env.get_perceived_obstacles(agent_position)

        #check if any perceived obstacle is blocking our planned path
        path_blocked = (
            path is None
            or len(path) < 2
            or any(cell in perceived for cell in path[1:])
        )

        #make fresh A* search from our position if blocked
        if path_blocked:
            path, nodes, plan_ms = astar_search(env, agent_position, env.goal, perceived)
            total_nodes += nodes
            total_time += plan_ms
            replans += 1

        #make the agent stay in place if temporarily boxed in if not then move to next step on path
        next_pos = path[1] if (path is not None and len(path) >= 2) else agent_position

        prev_obstacles = set(env.dynamic_obstacles)
        env.step_obstacles(agent_position)
        steps += 1

        if env.is_collision(agent_position, next_pos, prev_obstacles):
            return SimulationResult(
                "Replanning A*", True, False, False, replans, total_nodes, steps, total_time
            )

        agent_position = next_pos
        if path is not None and len(path) >= 2 and next_pos == path[1]:
            path = path[1:]

    success = agent_position == env.goal
    timed_out = not success and steps >= max_steps
    return SimulationResult(
        "Replanning A*", False, success, timed_out, replans, total_nodes, steps, total_time
    )

def plan_once(env: DynamicGridEnvironment, max_steps: Optional[int] = None) -> SimulationResult:
    #computes path once at the start and follows it
    if max_steps is None:
        max_steps = env.size * env.size * 4

    agent_pos = env.start
    initial_obstacles = env.get_perceived_obstacles(agent_pos)
    path, nodes, plan_ms = astar_search(env, agent_pos, env.goal, initial_obstacles)

    #if there are no initial path found return early 
    if path is None:
        return SimulationResult("Plan-Once A*", False, False, False, 0, nodes, 0, plan_ms)

    steps = 0
    for next_pos in path[1:]:
        if steps >= max_steps:
            return SimulationResult("Plan-Once A*", False, False, True, 0, nodes, steps, plan_ms)

        #checking if agent gets blocked by a moving obstacle
        prev_obstacles = set(env.dynamic_obstacles)
        env.step_obstacles(agent_pos)
        steps += 1

        if env.is_collision(agent_pos, next_pos, prev_obstacles):
            return SimulationResult("Plan-Once A*", True, False, False, 0, nodes, steps, plan_ms)

        agent_pos = next_pos
        if agent_pos == env.goal:
            return SimulationResult("Plan-Once A*", False, True, False, 0, nodes, steps, plan_ms)

    return SimulationResult("Plan-Once A*", False, agent_pos == env.goal, False, 0, nodes, steps, plan_ms)

if __name__ == "__main__":
    #compare the plan-once and replanning in the same map seed
    env1 = DynamicGridEnvironment(size=20, static_wall_density=0.15, dynamic_obstacle_density=0.15, seed=7)
    res_once = plan_once(env1)

    env2 = DynamicGridEnvironment(size=20, static_wall_density=0.15, dynamic_obstacle_density=0.15, seed=7)
    res_replan = replanning(env2)

    print("Plan-Once:", res_once)
    print("Replanning:", res_replan)
