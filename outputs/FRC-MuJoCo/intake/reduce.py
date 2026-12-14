"""Validate and reduce an STL without altering its source."""
import argparse
from io import BytesIO
from pathlib import Path
import struct

import fast_simplification
import numpy as np
import trimesh

DEFAULT_TARGET = 190_000
MAX_FACES = 199_999


def binary_face_count(content):
    if len(content) < 84:
        return None
    count = struct.unpack_from("<I", content, 80)[0]
    return count if count > 0 and len(content) == 84 + 50 * count else None


def reduce_bytes(content, target=DEFAULT_TARGET):
    if type(target) is not int or not 1 <= target <= MAX_FACES:
        raise ValueError(f"Choose a triangle target from 1 to {MAX_FACES:,}.")
    source_count = binary_face_count(content)
    if source_count is None and not content.lstrip().lower().startswith(b"solid"):
        raise ValueError("The file is not a complete binary or ASCII STL.")
    mesh = trimesh.load_mesh(BytesIO(content), file_type="stl")
    if not len(mesh.faces) or not np.isfinite(mesh.vertices).all():
        raise ValueError("The STL has no usable triangles or contains invalid coordinates.")
    source_faces = len(mesh.faces)
    original_bounds = mesh.bounds.copy()
    if source_faces > target:
        points, faces = fast_simplification.simplify(
            np.ascontiguousarray(mesh.vertices), np.ascontiguousarray(mesh.faces),
            target_count=target, agg=3,
        )
        mesh = trimesh.Trimesh(vertices=points, faces=faces, process=False)
    result = trimesh.exchange.stl.export_stl(mesh)
    count = binary_face_count(result)
    if count is None or count > target or not np.isfinite(mesh.vertices).all():
        raise ValueError("Could not produce a valid STL at the requested triangle target.")
    shift = float(np.max(np.abs(mesh.bounds - original_bounds)))
    return result, {"input_faces": source_count or source_faces, "output_faces": count,
                    "input_encoding": "binary" if source_count is not None else "ASCII",
                    "max_bounds_shift": shift}


def reduce_file(source, destination, target=DEFAULT_TARGET):
    source, destination = Path(source), Path(destination)
    if source.resolve() == destination.resolve() or (
        destination.exists() and source.samefile(destination)
    ):
        raise ValueError("Choose a new filename so the original STL is preserved.")
    data, report = reduce_bytes(source.read_bytes(), target)
    destination.write_bytes(data)
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("destination", type=Path)
    parser.add_argument("--target", type=int, default=DEFAULT_TARGET)
    args = parser.parse_args()
    report = reduce_file(args.source, args.destination, args.target)
    print(f"{report['input_faces']:,} → {report['output_faces']:,} triangles")
    print(f"Largest bounds shift: {report['max_bounds_shift']:.6g} STL units")
