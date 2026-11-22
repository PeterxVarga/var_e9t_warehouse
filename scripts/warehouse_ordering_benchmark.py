#!/usr/bin/env python3
"""Reproduce 100 fixed-seed warehouse pickup-order comparisons.

The installed compare_ordering module supplies geometry validation against the
installed Gazebo SDF, complete depot-return plan construction, three ordering
strategies, one warmup and five timed builds per strategy, and exhaustive
reference permutations. No robot or Gazebo simulation is run here.
"""

import hashlib
import json
import math
from pathlib import Path
import platform
import random
import statistics
import sys

from ament_index_python.packages import get_package_share_directory
from warehouse_planning.compare_ordering import compare, _checked_graph


SEED = 221126
SIZES = range(4, 9)
CASES_PER_SIZE = 20
REPEAT = 5
STRATEGIES = ("fifo", "nn", "nn-2opt")
GRAPH_PATH = (Path(__file__).resolve().parents[1]
              / "src/warehouse_planning/config/warehouse_graph.json")


def benchmark():
    """Build one deterministic request stream and measure each once."""
    # _checked_graph both loads the exact repo graph and validates its geometry
    # against the installed warehouse_sim world; do this before drawing requests.
    graph, graph_sha256 = _checked_graph(GRAPH_PATH)
    world_path = (Path(get_package_share_directory("warehouse_sim"))
                  / "worlds/warehouse.sdf")
    world_sha256 = hashlib.sha256(world_path.read_bytes()).hexdigest()
    candidates = sorted(node for node in graph.nodes if node != graph.depot)
    if len(candidates) < max(SIZES):
        raise ValueError("not enough distinct non-depot pickup nodes")
    rng = random.Random(SEED)
    cases = []
    for size in SIZES:
        for index in range(CASES_PER_SIZE):
            # Important: preserve random.sample's order; do not sort the draw.
            requests = rng.sample(candidates, size)
            result = compare(graph, requests, repeat=REPEAT, exact=True)
            assert len(set(requests)) == size and graph.depot not in requests
            assert result["reference"]["permutations_evaluated"] == math.factorial(size)
            rows = {row["strategy"]: row for row in result["strategies"]}
            assert set(rows) == set(STRATEGIES)
            assert rows["nn-2opt"]["distance_m"] <= rows["nn"]["distance_m"] + 1e-9
            assert all(len(row["planning_time_ns_samples"]) == REPEAT
                       and row["distance_gap_m"] >= -1e-9
                       for row in rows.values())
            cases.append({
                "size": size,
                "within_size_index": index + 1,
                "requests": requests,
                "reference": result["reference"],
                "strategies": result["strategies"],
            })

    def is_optimal(case, name):
        row = next(row for row in case["strategies"]
                   if row["strategy"] == name)
        return math.isclose(row["distance_m"], case["reference"]["distance_m"],
                            abs_tol=1e-9, rel_tol=1e-12)

    summary = {}
    for name in STRATEGIES:
        rows = [next(row for row in case["strategies"]
                     if row["strategy"] == name) for case in cases]
        worst = max(range(len(cases)),
                    key=lambda j: (rows[j]["distance_gap_m"], -j))
        counts = {str(size): sum(is_optimal(case, name) for case in cases
                                 if case["size"] == size) for size in SIZES}
        summary[name] = {
            "optimal_cases": sum(counts.values()),
            "optimal_by_size": counts,
            "median_planning_us_of_case_medians": (
                statistics.median(row["planning_time_ns_median"]
                                  for row in rows) / 1000),
            "worst_gap_m": rows[worst]["distance_gap_m"],
            "worst_gap_case": {
                "size": cases[worst]["size"],
                "within_size_index": cases[worst]["within_size_index"],
                "requests": cases[worst]["requests"],
                "planned_distance_m": rows[worst]["distance_m"],
                "exact_distance_m": cases[worst]["reference"]["distance_m"],
            },
        }

    return {
        "schema_version": 1,
        "kind": "offline graph-only pickup ordering, not robot execution",
        "graph_sha256": graph_sha256,
        "world_sha256": world_sha256,
        "frame": graph.frame,
        "depot": graph.depot,
        "candidate_nodes_sorted": candidates,
        "seed": SEED,
        "rng": "random.Random(seed), one instance, sizes outer loop then draws",
        "draw": "rng.sample(sorted(non_depot_nodes), size), preserve sample order",
        "sizes": list(SIZES),
        "cases_per_size": CASES_PER_SIZE,
        "warmups_per_strategy_per_case": 1,
        "timed_builds_per_strategy_per_case": REPEAT,
        "python_version": platform.python_version(),
        "platform": platform.platform(),
        "clock": "time.perf_counter_ns; full plan construction; no graph load / exact reference time",
        "total_cases": len(cases),
        "summary": summary,
        "cases": cases,
    }


def main():
    report = benchmark()
    json.dump(report, sys.stdout, indent=2, allow_nan=False)
    sys.stdout.write("\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
