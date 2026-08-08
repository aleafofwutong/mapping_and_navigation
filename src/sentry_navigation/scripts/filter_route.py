#!/usr/bin/env python3
"""Filter a route JSON and preserve both raw and collision-checked paths."""

import argparse
import json
from pathlib import Path
import sys

from trajectory_filter_core import (
    FilterConfig,
    filter_route,
    load_occupancy_map,
    result_metadata,
)


def parse_arguments():
    parser = argparse.ArgumentParser()
    parser.add_argument("--route", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--map", type=Path)
    parser.add_argument("--spacing", type=float, default=0.05)
    parser.add_argument("--smoothness", type=float, default=12.0)
    parser.add_argument("--robust-scale", type=float, default=0.08)
    parser.add_argument("--iterations", type=int, default=8)
    parser.add_argument("--max-deviation", type=float, default=0.18)
    parser.add_argument("--collision-sample-spacing", type=float, default=0.025)
    parser.add_argument("--robot-radius", type=float, default=0.0)
    parser.add_argument("--backoff-steps", type=int, default=20)
    parser.add_argument("--max-route-points", type=int, default=20000)
    parser.add_argument("--max-collision-samples", type=int, default=200000)
    return parser.parse_args()


def resolve_map_path(route_data, route_path, explicit_map):
    if explicit_map is not None:
        return explicit_map.expanduser().resolve(strict=True)
    configured = route_data.get("output_map") or route_data.get("source_map")
    if not configured:
        return None
    configured_path = Path(configured).expanduser()
    candidates = [configured_path]
    if not configured_path.is_absolute():
        candidates.append(route_path.parent / configured_path)
    candidates.append(route_path.parent / configured_path.name)
    for candidate in candidates:
        if candidate.is_file():
            return candidate.resolve()
    raise FileNotFoundError("route map YAML is unavailable: {}".format(configured))


def main():
    args = parse_arguments()
    route_path = args.route.expanduser().resolve(strict=True)
    route_data = json.loads(route_path.read_text(encoding="utf-8"))
    route = route_data.get("filtered_route_xy") or route_data.get("route_xy")
    if route is None:
        raise ValueError("route JSON does not contain route_xy")
    map_path = resolve_map_path(route_data, route_path, args.map)
    occupancy_map = None if map_path is None else load_occupancy_map(map_path)
    config = FilterConfig(
        spacing=args.spacing,
        smoothness=args.smoothness,
        robust_scale=args.robust_scale,
        iterations=args.iterations,
        max_deviation=args.max_deviation,
        collision_sample_spacing=args.collision_sample_spacing,
        robot_radius=args.robot_radius,
        backoff_steps=args.backoff_steps,
        max_route_points=args.max_route_points,
        max_collision_samples=args.max_collision_samples,
    )
    result = filter_route(route, config, occupancy_map)
    output_data = dict(route_data)
    output_data["source_route"] = str(route_path)
    output_data["filter_map"] = None if map_path is None else str(map_path)
    output_data["raw_route_xy"] = result.raw_resampled.tolist()
    output_data["filtered_route_xy"] = result.filtered.tolist()
    output_data["route_xy"] = result.filtered.tolist()
    output_data["trajectory_filter"] = result_metadata(result, config)

    output_path = args.output.expanduser().resolve()
    output_path.parent.mkdir(parents=True, exist_ok=True)
    output_path.write_text(
        json.dumps(output_data, ensure_ascii=True, indent=2) + "\n",
        encoding="utf-8",
    )
    print(
        json.dumps(
            {
                "output": str(output_path),
                "points": len(result.filtered),
                "collision_safe": result.collision_safe,
                "safety_blend": result.safety_blend,
                "metrics": result.metrics,
            },
            indent=2,
        )
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
