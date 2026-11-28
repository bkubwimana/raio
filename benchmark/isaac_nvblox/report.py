"""Summarize the timed runs and check reconstruction equivalence."""

import argparse
from collections import Counter
import json
from pathlib import Path
from statistics import median, quantiles


def load_mesh(path):
    with path.open() as stream:
        if (stream.readline().strip(), stream.readline().strip()) != ("ply", "format ascii 1.0"):
            raise ValueError(f"Unsupported mesh format in {path}")
        elements = {}
        for line in stream:
            parts = line.split()
            if parts[0] == "end_header":
                break
            if parts[0] == "element":
                elements[parts[1]] = int(parts[2])
        vertices = []
        for _ in range(elements["vertex"]):
            x, y, z, nx, ny, nz, r, g, b = stream.readline().split()
            vertices.append(tuple(map(float, (x, y, z))))
        surfaces = Counter()
        for _ in range(elements["face"]):
            size, *indices = map(int, stream.readline().split())
            if size != 3 or len(indices) != 3:
                raise ValueError(f"Non-triangular mesh in {path}")
            surfaces[tuple(sorted(vertices[i] for i in indices))] += 1
        if stream.read().strip() or not vertices or not surfaces:
            raise ValueError(f"Invalid mesh output in {path}")
    return Counter(vertices), surfaces


def percentiles(values):
    return {"p50": median(values) / 1e6, "p95": quantiles(values, n=100, method="inclusive")[94] / 1e6}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", type=Path)
    args = parser.parse_args()
    reference_vertices, reference_faces = load_mesh(args.runs / "direct-1" / "mesh.ply")
    results = {}
    for folder in sorted(args.runs.iterdir()):
        samples = json.loads((folder / "samples.json").read_text())
        if [sample["index"] for sample in samples] != list(range(60)):
            raise ValueError(f"Incomplete replay in {folder}")
        vertices, faces = load_mesh(folder / "mesh.ply")
        results[folder.name] = {
            "samples": len(samples),
            "round_trip_ms": percentiles([s["round_trip_ns"] for s in samples]),
            "mapper_ms": percentiles([s["native_ns"] for s in samples]),
            "outside_mapper_ms": percentiles([s["round_trip_ns"] - s["native_ns"] for s in samples]),
            "geometry": {
                "vertices": vertices.total(),
                "triangles": faces.total(),
                "matching_vertex_positions": (vertices & reference_vertices).total(),
                "matching_triangles": (faces & reference_faces).total(),
            },
        }
    print(json.dumps(results, indent=2))


if __name__ == "__main__":
    main()
