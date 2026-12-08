import csv
import statistics
from typing import List

from agents import SimulationResult, plan_once, replanning
from environment import DynamicGridEnvironment


def benchmark(output_csv: str = "results.csv", num_seeds: int = 50) -> None:
    #testing parameters on all grids, obstacles, and speeds
    grid_sizes = [20, 50]
    dynamic_densities = [0.05, 0.15, 0.25]
    move_intervals = [1, 2]
    static_density = 0.15

    rows = []
    print(f"{'Grid':<7} {'DynDens':<8} {'Interval':<9} {'Algorithm':<16} {'Success%':<10} {'AvgNodes':<11} {'AvgTime(ms)':<12} {'AvgReplans':<10}")
    print("-" * 88)

    #loop through every type of combination of grid size, obstacles, and speeds
    for size in grid_sizes:
        for dyn_density in dynamic_densities:
            for interval in move_intervals:
                #compare the two types of Plan-Once vs Replanning A* on identical maps
                for algo_name, runner in [
                    ("Replanning A*", replanning),
                    ("Plan-Once A*", plan_once),
                ]:
                    batch_results: List[SimulationResult] = []

                    #run 50 seeds per setup
                    for seed in range(num_seeds):
                        env = DynamicGridEnvironment(
                            size=size,
                            static_wall_density=static_density,
                            dynamic_obstacle_density=dyn_density,
                            obstacle_move_interval=interval,
                            sensor_radius=None,
                            seed=seed,
                        )
                        res = runner(env)
                        batch_results.append(res)

                        #show each individual trial metrics for our CSV export
                        rows.append({
                            "grid_size": f"{size}x{size}",
                            "static_wall_density": static_density,
                            "dynamic_obstacle_density": dyn_density,
                            "obstacle_move_interval": interval,
                            "seed": seed,
                            "algorithm": res.algorithm,
                            "success": int(res.success),
                            "collision": int(res.collision),
                            "timed_out": int(res.timed_out),
                            "steps_taken": res.steps_taken,
                            "replans": res.replans,
                            "nodes_expanded": res.total_nodes_expanded,
                            "planning_time_ms": round(res.total_planning_time_ms, 4),
                        })

                    #calculate the average of all seeds for this
                    success_rate = 100.0 * sum(r.success for r in batch_results) / num_seeds
                    avg_nodes = statistics.mean(r.total_nodes_expanded for r in batch_results)
                    avg_time = statistics.mean(r.total_planning_time_ms for r in batch_results)
                    avg_replans = statistics.mean(r.replans for r in batch_results)

                    print(
                        f"{size}x{size:<4} {dyn_density:<8.2f} {interval:<9} "
                        f"{algo_name:<16} {success_rate:<10.1f} {avg_nodes:<11.1f} "
                        f"{avg_time:<12.3f} {avg_replans:<10.2f}"
                    )

 #export all results to CSV
    with open(output_csv, mode="w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)

    print(f"\nSaved {len(rows)} individual trial records to {output_csv}.")


if __name__ == "__main__":
    benchmark()