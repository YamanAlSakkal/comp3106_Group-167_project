# 2D GRID/MAP 167
import random
from collections import deque
from typing import List,Optional,Set, Tuple

Coord = Tuple[int, int]


class DynamicGridEnvironment:
    #2D grid environment with static walls

    def __init__(
        self,
        size: int= 20,
        static_wall_density: float = 0.15,
        dynamic_obstacle_density: float = 0.10,
        obstacle_move_interval: int = 1,
        sensor_radius: Optional[int] = None,
        seed: int = 42,
    ):
        self.size= size
        self.static_wall_density =static_wall_density
        self.dynamic_obstacle_density =dynamic_obstacle_density
        self.obstacle_move_interval = max(1, obstacle_move_interval)
        self.sensor_radius=sensor_radius
        self.rng = random.Random(seed)

        self.start:Coord = (0, 0)
        self.goal: Coord = (size - 1, size - 1)
        self.non_moving_walls:Set[Coord] = set()
        self.dynamic_obstacles: List[Coord] = []
        self.step_count: int = 0

        self._generate_non_moving_map()

    def _generate_non_moving_map(self) -> None:
        #Generates non-moving walls till valid path shows up
        while True:
            self.non_moving_walls.clear()
            for r in range(self.size):
                for c in range(self.size):
                    if (r, c) in (self.start, self.goal):
                        continue
                    if self.rng.random() < self.static_wall_density:
                        self.non_moving_walls.add((r,c))

            if self._static_path_exists():
                break

        # Place moving obstcles on valid free cells
        free_cells = [
            (r, c)
            for r in range(self.size)
            for c in range(self.size)
            if (r, c) not in self.non_moving_walls and (r, c) not in (self.start, self.goal)
        ]
        num_obstacles = int(len(free_cells) *self.dynamic_obstacle_density)
        self.dynamic_obstacles = self.rng.sample(free_cells, num_obstacles)

    def _static_path_exists(self) -> bool:
        """BFS check ensuring non-moving walls do not completely seal off the goal."""
        visited = {self.start}
        queue = deque([self.start])
        while queue:
            r, c = queue.popleft()
            if (r, c) == self.goal:
                return True
            for nr, nc in self.get_neighbors((r, c)):
                if (nr, nc) not in visited and (nr, nc) not in self.non_moving_walls:
                    visited.add((nr,nc))
                    queue.append((nr,nc))
        return False

    def get_neighbors(self,pos: Coord) -> List[Coord]:
        #returns valid 4-directional neighbors
        r, c = pos
        candidates = [(r - 1, c), (r + 1, c), (r, c - 1), (r, c + 1)]
        return [
            (nr, nc)
            for nr, nc in candidates
            if 0 <= nr < self.size and 0<= nc < self.size
        ]

    def get_perceived_obstacles(self,agent_pos: Coord) -> Set[Coord]:
        """Returns moving obstacles visible to the agent (all if sensor_radius is None)."""
        if self.sensor_radius is None:
            return set(self.dynamic_obstacles)

        ar, ac = agent_pos
        return {
            (orow, ocol)
            for (orow, ocol) in self.dynamic_obstacles
            if abs(ar - orow) + abs(ac - ocol) <= self.sensor_radius
        }

    def step_obstacles(self, agent_pos:Coord) -> None:
        """Moves dynamic obstacles via non-overlapping random walk every k ticks."""
        self.step_count += 1
        if self.step_count % self.obstacle_move_interval != 0:
            return

        occupied =set(self.dynamic_obstacles)
        updated_positions: List[Coord] = []

        for obs in self.dynamic_obstacles:
            occupied.remove(obs)
            valid_moves = [
                n
                for n in self.get_neighbors(obs)
                if n not in self.non_moving_walls
                and n not in occupied
                and n != self.goal
            ]
            choices =valid_moves + [obs]
            next_pos= self.rng.choice(choices)
            occupied.add(next_pos)
            updated_positions.append(next_pos)

        self.dynamic_obstacles=updated_positions

    def is_collision(self, prev_agent:Coord,next_agent:Coord, prev_obstacles:Set[Coord]) -> bool:
        """Detects direct cell collision or head-on swap collision with a moving obstacle."""
        current_obstacles = set(self.dynamic_obstacles)
        if next_agent in current_obstacles:
            return True
        if next_agent in prev_obstacles and prev_agent in current_obstacles:
            return True
        return False


if __name__ == "__main__":
    env = DynamicGridEnvironment(size=10,static_wall_density=0.20,dynamic_obstacle_density=0.10,seed=42)
    print(f"Generated {env.size}x{env.size} grid | Static walls: {len(env.non_moving_walls)} | Moving obstacles:{len(env.dynamic_obstacles)}")
    env.step_obstacles(env.start)
    print(f"Obstacles after 1 step: {env.dynamic_obstacles}")