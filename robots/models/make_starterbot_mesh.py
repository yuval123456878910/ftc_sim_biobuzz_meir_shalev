"""Turn goBILDA's StarterBot CAD (converted to GLB) into a light, colored PLY in the simulator's robot
frame: x forward, y left, z up, inches. Usage: python -I make_starterbot_mesh.py in.glb out.ply

Make in.glb from goBILDA's STEP file first:
    pip install cascadio fast-simplification scipy
    python -c "import cascadio; cascadio.step_to_glb('3200-2627-0004.step', 'in.glb', tol_linear=0.5, tol_angular=0.8)"
"""
import sys

import fast_simplification
import numpy as np
import trimesh

src, dst = sys.argv[1], sys.argv[2]
scene = trimesh.load(src)

# CAD: front of the robot is -y, z up, origin at the wheel axles (wheel bottoms at z = -52 mm)
# robot frame: x forward (= -CAD y), y left (= CAD x)  -> rotate +90 deg about z
R = trimesh.transformations.rotation_matrix(np.pi / 2, [0, 0, 1])

parts, colors = [], []
kept = dropped = 0
for node in scene.graph.nodes_geometry:
    T, g = scene.graph[node]
    m = scene.geometry[g]
    if not isinstance(m, trimesh.Trimesh) or len(m.faces) == 0:
        continue
    v = trimesh.transform_points(m.vertices, R @ T)
    diag = np.linalg.norm(v.max(0) - v.min(0))
    if diag < 0.014:              # screws, nuts, washers: invisible at sim scale
        dropped += 1
        continue
    f = m.faces
    # color: material base color (or vertex/face colors)
    try:
        col = m.visual.to_color().face_colors[0]
    except Exception:
        col = np.array([160, 165, 175, 255])
    mat = getattr(m.visual, "material", None)
    if mat is not None and getattr(mat, "baseColorFactor", None) is not None:
        col = np.array(mat.baseColorFactor, dtype=float)
        if col.max() <= 1.0:
            col = col * 255
    col = np.asarray(col, dtype=np.uint8)
    if col[:3].min() > 220:
        # clear polycarbonate gridplates come out pure white: show them as light tinted plastic
        col = np.array([150, 165, 180, 255], dtype=np.uint8)
    # the simulator's light adds brightness on top of the color: darken a bit so parts keep contrast
    col = np.concatenate([(col[:3] * 0.78).astype(np.uint8), col[3:]])
    n = len(f)
    if any(k in node for k in ("Roller", "Pin:")) or (n > 400 and diag < 0.035):
        # mecanum rollers and other small round parts: a convex hull keeps their shape with few triangles
        try:
            h = trimesh.Trimesh(v, f, process=False).convex_hull
            v, f = h.vertices, h.faces
            if len(f) > 300:
                v, f = fast_simplification.simplify(v.astype(np.float32), f.astype(np.int32), target_count=300)
            n = 0
        except Exception:
            pass
    if n > 400:
        # keep big flat parts light, but leave enough of round parts (wheels) to look round
        target = max(0.0, 1.0 - max(160, n * 0.03) / n)
        try:
            v2, f2 = fast_simplification.simplify(v.astype(np.float32), f.astype(np.int32), target_reduction=target)
            if len(f2) > 0:
                v, f = v2, f2
        except Exception:
            pass
    parts.append(trimesh.Trimesh(v, f, process=False))
    colors.append(np.tile(col, (len(f), 1)))
    kept += 1

mesh = trimesh.util.concatenate(parts)
mesh.visual = trimesh.visual.ColorVisuals(mesh, face_colors=np.vstack(colors))
mesh.apply_scale(1000 / 25.4)       # m -> inches
print("kept", kept, "dropped", dropped, "faces", len(mesh.faces))
print("bounds (in)", np.round(mesh.bounds, 2), "extents", np.round(mesh.extents, 2))
mesh.export(dst)
