#2D GRID/MAP 167
import random
from collections import deque
from typing import List,Set,Tuple

Coord = Tuple[int, int]


class DynamicGridEnvironment:
#2d grid rid Environment with static walls

    def init(
        self,
        size: int = 20,
        static_wall_density: float =0.15,
        seed: int = 42,
    ):
        self.size=size
        self.static_wall_density = static_wall_density
        self.rng =random.Random(seed)

        self.start: Coord = (0, 0)
        self.goal:Coord = (size - 1, size - 1)
        self.non_moving_walls: Set[Coord] =set()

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
                        self.non_moving_walls.add((r, c))

            if self._static_path_exists():
                break



    def get_neighbors(self,pos: Coord) -> List[Coord]:
        #Returns valid 4-directional
        r,c =pos
        candidates = [(r - 1,c), (r + 1,c), (r, c - 1), (r, c + 1)]
        return [
            (nr, nc)
            for nr, nc in candidates
            if 0 <= nr < self.size and 0 <= nc < self.size
        ]


if name =="main":
    env = DynamicGridEnvironment(size=10, static_wall_density=0.20,seed=42)
    print(f"Generated {env.size}x{env.size} static grid with {len(env.non_moving_walls)} walls.")
    print(f"Solvable static path exists:{env._static_path_exists()}")
