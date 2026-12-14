"""Load a robot CAD export (STL, OBJ, GLB/GLTF, PLY, 3MF, OFF ...) with trimesh and turn it into a
Panda3D node, already converted into the robot frame (x forward, y left, z up, inches)."""
import math
import os

import numpy as np
from panda3d.core import (Geom, GeomNode, GeomTriangles, GeomVertexArrayFormat, GeomVertexData,
                          GeomVertexFormat, InternalName, NodePath)

UNIT_TO_INCH = {"in": 1.0, "mm": 1 / 25.4, "cm": 1 / 2.54, "m": 39.3701}
SUPPORTED = (".stl", ".obj", ".glb", ".gltf", ".ply", ".off", ".3mf", ".dae")

_FORMAT = None


def _vertex_format():
    global _FORMAT
    if _FORMAT is None:
        af = GeomVertexArrayFormat()
        af.add_column(InternalName.get_vertex(), 3, Geom.NT_float32, Geom.C_point)
        af.add_column(InternalName.get_normal(), 3, Geom.NT_float32, Geom.C_normal)
        af.add_column(InternalName.get_color(), 4, Geom.NT_float32, Geom.C_color)
        _FORMAT = GeomVertexFormat.register_format(GeomVertexFormat(af))
    return _FORMAT


def _euler_matrix(rx, ry, rz):
    rx, ry, rz = (math.radians(a) for a in (rx, ry, rz))
    cx, sx, cy, sy, cz, sz = math.cos(rx), math.sin(rx), math.cos(ry), math.sin(ry), math.cos(rz), math.sin(rz)
    Rx = np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]])
    Ry = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]])
    Rz = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def guess_units(extent):
    """A FTC robot is ~18 in. Guess what unit the file was exported in from its biggest dimension."""
    if extent > 120:
        return "mm"
    if extent > 30:
        return "cm"
    if extent < 3:
        return "m"
    return "in"


_CACHE = {}


def load_mesh(path):
    key = (os.path.abspath(path), os.path.getmtime(path))
    if key not in _CACHE:
        _CACHE.clear()
        _CACHE[key] = _load_mesh(path)
    return _CACHE[key]


def _load_mesh(path):
    import trimesh
    loaded = trimesh.load(path, force="scene", process=False)
    meshes = []
    if isinstance(loaded, trimesh.Scene):
        for geom_name, (transform, gname) in [(n, loaded.graph[n]) for n in loaded.graph.nodes_geometry]:
            g = loaded.geometry[gname]
            if isinstance(g, trimesh.Trimesh) and len(g.faces):
                # build a new mesh instead of g.copy(): copying a face-colored mesh makes trimesh
                # convert colors through scipy, which isn't installed
                try:
                    fc = _raw_face_colors(g)
                    fc = fc if fc is not None and len(fc) == len(g.faces) else None
                except Exception:
                    fc = None
                v = trimesh.transform_points(g.vertices, transform)
                meshes.append(trimesh.Trimesh(v, g.faces, face_colors=fc, process=False))
    elif isinstance(loaded, trimesh.Trimesh):
        meshes = [loaded]
    if not meshes:
        raise ValueError("No triangles found in that file")
    return meshes


def _raw_face_colors(m):
    """Per-face RGBA (0-255) from textured/material meshes (to_color) and colored meshes (PLY, OBJ)."""
    vis = m.visual
    if hasattr(vis, "to_color"):            # TextureVisuals: material / texture -> colors
        vis = vis.to_color()
    return vis.face_colors


def _face_colors(m, default):
    try:
        fc = _raw_face_colors(m)
        if fc is not None and len(fc) == len(m.faces):
            fc = np.asarray(fc, dtype=np.float32) / 255.0
            # a mesh with no real colors comes back all the same default grey -> use our color
            if np.allclose(fc, fc[0]) and np.allclose(fc[0, :3], 102 / 255, atol=0.02):
                raise ValueError
            return fc
    except Exception:
        pass
    return np.tile(np.array(default, dtype=np.float32), (len(m.faces), 1))


_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def resolve_model_path(path):
    """Model paths in a robot JSON may be absolute, or relative to the robots/ folder (so a robot
    folder can be copied to another computer)."""
    if not path or os.path.isabs(path):
        return path
    for base in (os.path.join(_ROOT, "robots"), _ROOT):
        p = os.path.join(base, path)
        if os.path.exists(p):
            return p
    return os.path.join(_ROOT, "robots", path)


DRAW_TRIS = 60000     # CAD exports can have 300k+ triangles: drawn with at most this many (see simplify)


def simplify(V, C, max_tris):
    """Fewer triangles for drawing (vertex clustering): vertices closer than a grid step are merged and the
    triangles that collapse are dropped. Takes the smallest step (0.05-0.5 in) that gives <= max_tris.
    V: (3F, 3) inches, C: (F, 3, 4) colors. Returns (V, C, step or None)."""
    F = len(V) // 3
    if F <= max_tris:
        return V, C, None
    for cell in (0.05, 0.1, 0.15, 0.2, 0.3, 0.5):
        q = np.floor((V - V.min(0)) / cell).astype(np.int64)
        dims = q.max(0) + 1
        key = (q[:, 0] * dims[1] + q[:, 1]) * dims[2] + q[:, 2]
        uniq, inv = np.unique(key, return_inverse=True)
        f = inv.reshape(-1, 3)
        ok = np.nonzero((f[:, 0] != f[:, 1]) & (f[:, 1] != f[:, 2]) & (f[:, 0] != f[:, 2]))[0]
        fs = np.sort(f[ok], axis=1)
        k2 = (fs[:, 0] * len(uniq) + fs[:, 1]) * len(uniq) + fs[:, 2]
        _, first = np.unique(k2, return_index=True)       # the same triangle twice (two faces of a thin wall)
        keep = ok[np.sort(first)]
        if len(keep) <= max_tris or cell == 0.5:
            cnt = np.bincount(inv, minlength=len(uniq)).astype(np.float64)[:, None]
            mean = np.stack([np.bincount(inv, weights=V[:, a], minlength=len(uniq)) for a in range(3)], 1) / cnt
            return mean[f[keep]].reshape(-1, 3), C[keep], cell
    return V, C, None


def build_robot_model(model_cfg, default_color=(0.62, 0.66, 0.72, 1.0)):
    """Returns (NodePath in Ursina robot-local coords, info dict)."""
    path = resolve_model_path(model_cfg["file"])
    meshes = load_mesh(path)
    verts, norms, cols = [], [], []
    for m in meshes:
        tri = np.asarray(m.vertices, dtype=np.float64)[np.asarray(m.faces)]          # (F,3,3)
        n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
        n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-12
        verts.append(tri.reshape(-1, 3))
        norms.append(np.repeat(n, 3, axis=0))
        cols.append(np.repeat(_face_colors(m, default_color), 3, axis=0))
    V = np.concatenate(verts)
    N = np.concatenate(norms)
    C = np.concatenate(cols)

    # glTF files are Y-up: turn them Z-up like CAD exports
    if os.path.splitext(path)[1].lower() in (".glb", ".gltf"):
        R0 = _euler_matrix(90, 0, 0)
        V, N = V @ R0.T, N @ R0.T

    units = model_cfg.get("units", "auto")
    extent = float((V.max(0) - V.min(0)).max())
    if units == "auto":
        units = guess_units(extent)
    k = UNIT_TO_INCH.get(units, 1.0) * float(model_cfg.get("scale", 1.0))
    R = _euler_matrix(*model_cfg.get("rotation", [0, 0, 0]))
    V = (V * k) @ R.T
    N = N @ R.T
    # center on the robot: middle of the footprint, bottom on the floor
    lo, hi = V.min(0), V.max(0)
    V -= np.array([(lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, lo[2]])
    V += np.array(model_cfg.get("offset", [0, 0, 0]), dtype=float)
    size = hi - lo
    tris_robot = V.reshape(-1, 3, 3).copy()          # for click-to-place picking (full detail)
    full_tris = len(tris_robot)
    V, C, cell = simplify(V, C.reshape(-1, 3, 4), DRAW_TRIS)
    C = C.reshape(-1, 4)
    t3 = V.reshape(-1, 3, 3)                          # flat normals of the simplified triangles
    N = np.cross(t3[:, 1] - t3[:, 0], t3[:, 2] - t3[:, 0])
    N /= np.linalg.norm(N, axis=1, keepdims=True) + 1e-12
    N = np.repeat(N, 3, axis=0)

    # robot frame (x fwd, y left, z up)  ->  Ursina local (x, y=up, z=left)
    Vu = V[:, [0, 2, 1]].astype(np.float32)
    Nu = N[:, [0, 2, 1]].astype(np.float32)
    # swapping two axes mirrors the mesh, so flip the triangle winding back
    Vu = Vu.reshape(-1, 3, 3)[:, ::-1].reshape(-1, 3)
    Nu = Nu.reshape(-1, 3, 3)[:, ::-1].reshape(-1, 3)
    C = C.reshape(-1, 3, 4)[:, ::-1].reshape(-1, 4).astype(np.float32)

    n = len(Vu)
    data = np.hstack([Vu, Nu, C]).astype(np.float32)
    vdata = GeomVertexData("robot", _vertex_format(), Geom.UH_static)
    vdata.unclean_set_num_rows(n)
    memoryview(vdata.modify_array(0)).cast("B")[:] = data.tobytes()
    prim = GeomTriangles(Geom.UH_static)
    prim.set_index_type(Geom.NT_uint32)
    idx = np.arange(n, dtype=np.uint32)
    handle = prim.modify_vertices()
    handle.unclean_set_num_rows(n)
    memoryview(handle).cast("B")[:] = idx.tobytes()
    geom = Geom(vdata)
    geom.add_primitive(prim)
    node = GeomNode("robot_model")
    node.add_geom(geom)
    np_ = NodePath(node)
    np_.set_two_sided(True)
    info = {"triangles": full_tris, "drawn_triangles": n // 3, "simplify_in": cell, "units": units, "size_in": [round(float(s), 1) for s in size],
            "raw_extent": round(extent, 2), "tris": tris_robot}
    return np_, info
