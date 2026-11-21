"""Triangle-mesh geometry utilities for experimental proximity measurements.

Distances are unsigned and do not establish surgical safety.
"""

import struct

import numpy as np
import trimesh


def load_meshlib_ply(path):
    """Read triangular geometry from the sponsor's MeshLib binary PLY.

    Returns a Trimesh object with coordinates in the source mesh units (mm).
    The source file is read-only and is never modified.
    """
    with open(path, "rb") as stream:
        header = []
        while True:
            line = stream.readline()
            if not line:
                raise ValueError("PLY header is incomplete.")

            decoded = line.decode("ascii").strip()
            header.append(decoded)

            if decoded == "end_header":
                break

        if "format binary_little_endian 1.0" not in header:
            raise ValueError("Expected binary little-endian PLY.")

        def element_count(name):
            prefix = f"element {name} "
            matches = [line for line in header if line.startswith(prefix)]
            if len(matches) != 1:
                raise ValueError(f"Expected one {name} element declaration.")
            return int(matches[0].split()[2])

        vertex_count = element_count("vertex")
        face_count = element_count("face")

        # This specific MeshLib export stores six float64 values per vertex:
        # x, y, z, nx, ny, nz.
        vertex_data = np.fromfile(
            stream, dtype="<f8", count=vertex_count * 6
        )
        if vertex_data.size != vertex_count * 6:
            raise ValueError("Incomplete PLY vertex data.")

        vertices = vertex_data.reshape(vertex_count, 6)[:, :3].copy()

        faces = []
        for _ in range(face_count):
            count_bytes = stream.read(1)
            if len(count_bytes) != 1:
                raise ValueError("Incomplete PLY face data.")

            vertex_total = struct.unpack("<B", count_bytes)[0]
            if vertex_total != 3:
                raise ValueError("Only triangular faces are supported.")

            index_bytes = stream.read(12)
            normal_bytes = stream.read(24)

            if len(index_bytes) != 12 or len(normal_bytes) != 24:
                raise ValueError("Incomplete PLY face record.")

            faces.append(struct.unpack("<iii", index_bytes))

    faces = np.asarray(faces, dtype=np.int64)

    if not np.all(np.isfinite(vertices)):
        raise ValueError("Mesh contains non-finite vertices.")

    if np.any(faces < 0) or np.any(faces >= len(vertices)):
        raise ValueError("Mesh contains invalid face indices.")

    return trimesh.Trimesh(vertices=vertices, faces=faces, process=False)


def nearest_surface_point(mesh, point_mm):
    """Return (closest_point_mm, unsigned_distance_mm, triangle_index)."""
    point = np.asarray(point_mm, dtype=float)

    if point.shape != (3,) or not np.all(np.isfinite(point)):
        raise ValueError("Point must contain three finite coordinates.")

    closest, distances, triangle_ids = mesh.nearest.on_surface(
        point.reshape(1, 3)
    )

    return closest[0], float(distances[0]), int(triangle_ids[0])


def transform_point(point, transform):
    """Transform a 3D point using a homogeneous 4x4 matrix.

    The point and matrix translation must use consistent length units.
    """
    point = np.asarray(point, dtype=float)
    transform = np.asarray(transform, dtype=float)

    if point.shape != (3,) or not np.all(np.isfinite(point)):
        raise ValueError("Point must contain three finite coordinates.")

    if transform.shape != (4, 4) or not np.all(np.isfinite(transform)):
        raise ValueError("Transform must be a finite 4x4 matrix.")

    if not np.allclose(transform[3], [0, 0, 0, 1]):
        raise ValueError("Invalid homogeneous transform bottom row.")

    homogeneous_point = np.append(point, 1.0)
    return (transform @ homogeneous_point)[:3]
