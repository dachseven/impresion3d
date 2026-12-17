#!/usr/bin/env python3
"""
reparar_prueba_techos.py - Repara prueba de techos.stl de SketchUp a malla 100% estanca (watertight)
sin deformar geometría ni mover paredes.

Estrategia:
- Malla 100% ortogonal: reconstruye cada intervalo Z exacto desde las caras horizontales (losas/techos)
  y secciones transversales 2D (muros/columnas).
- Da espesor real (0.15 m) hacia el interior a paredes de espesor cero y espesor de losa (0.20 m)
  al techo plano superior (Z=8.63..8.83) y losa base (Z=0.03..0.13).
- Fusiona todos los sólidos mediante unión booleana exacta con manifold3d.
- Exporta versiones 1:1, 1:100 (10x) y 1:50 (20x) listas para laminar.
"""

import os
import numpy as np
import trimesh
import manifold3d
from shapely.geometry import LineString, Polygon
from shapely.ops import unary_union, polygonize


INPUT_STL = r"c:\Users\ovied\Documents\abril\taller 2026\prueba de techos.stl"
OUT_DIR = r"c:\Users\ovied\Documents\abril\taller 2026"

Z_LEVELS = [0.03, 0.13, 2.13, 2.83, 3.03, 4.43, 5.03, 5.83, 6.03, 7.03, 8.63, 8.83]
SLAB_INTERVALS = {(0.03, 0.13), (2.83, 3.03), (5.83, 6.03), (8.63, 8.83)}
WALL_THICKNESS = 0.15


def get_horiz_poly(mesh: trimesh.Trimesh, z_target: float) -> Polygon:
    """Extrae la unión de triángulos horizontales en una cota Z."""
    n = np.abs(mesh.face_normals)
    f_idx = np.where((n[:, 2] > 0.999) & (np.abs(mesh.triangles_center[:, 2] - z_target) < 1e-3))[0]
    polys = []
    for fi in f_idx:
        p = Polygon(mesh.vertices[mesh.faces[fi]][:, :2])
        if p.is_valid and p.area > 1e-6:
            polys.append(p)
    if not polys:
        return Polygon()
    return unary_union(polys).buffer(0)


def thicken_line_inward(line: LineString, xmin: float, xmax: float, ymin: float, ymax: float, t: float = WALL_THICKNESS):
    """Engrosa un segmento 1D hacia el interior si está en el perímetro exterior, o simétricamente si es interior."""
    coords = list(line.coords)
    segs = []
    for i in range(len(coords) - 1):
        p1, p2 = np.array(coords[i]), np.array(coords[i + 1])
        d = p2 - p1
        if np.linalg.norm(d) < 1e-5:
            continue
        if abs(d[0]) < 1e-4:  # vertical (X cte)
            x = p1[0]
            y0, y1 = min(p1[1], p2[1]), max(p1[1], p2[1])
            if abs(x - xmax) < 0.02:
                segs.append(Polygon([(x - t, y0), (x, y0), (x, y1), (x - t, y1)]))
                continue
            elif abs(x - xmin) < 0.02:
                segs.append(Polygon([(x, y0), (x + t, y0), (x + t, y1), (x, y1)]))
                continue
        elif abs(d[1]) < 1e-4:  # horizontal (Y cte)
            y = p1[1]
            x0, x1 = min(p1[0], p2[0]), max(p1[0], p2[0])
            if abs(y - ymax) < 0.02:
                segs.append(Polygon([(x0, y - t), (x1, y - t), (x1, y), (x0, y)]))
                continue
            elif abs(y - ymin) < 0.02:
                segs.append(Polygon([(x0, y), (x1, y), (x1, y + t), (x0, y + t)]))
                continue
        segs.append(LineString([p1, p2]).buffer(t / 2.0, cap_style="square", join_style="mitre"))
    return unary_union(segs) if segs else Polygon()


def get_wall_poly(mesh: trimesh.Trimesh, z0: float, z1: float, xmin: float, xmax: float, ymin: float, ymax: float):
    """Extrae polígonos de muros y columnas en el intervalo [z0, z1] sin deformar."""
    zmid = 0.5 * (z0 + z1)
    sec = mesh.section(plane_origin=[0, 0, zmid], plane_normal=[0, 0, 1])
    if sec is None:
        return Polygon()
    lines = []
    for ent in sec.entities:
        pts = sec.vertices[ent.points][:, :2]
        for i in range(len(pts) - 1):
            if np.linalg.norm(pts[i] - pts[i + 1]) > 1e-5:
                lines.append(LineString([pts[i], pts[i + 1]]))
    u_lines = unary_union(lines)
    polys = list(polygonize(u_lines))
    wall_polys = [p for p in polys if (2.0 * p.area / p.length if p.length > 0 else 0) < 0.35]
    wall_u = unary_union(wall_polys).buffer(0)
    rem_lines = u_lines.difference(wall_u.buffer(1e-4))
    parts = [wall_u]
    if not rem_lines.is_empty:
        geoms = list(rem_lines.geoms) if hasattr(rem_lines, "geoms") else [rem_lines]
        for g in geoms:
            if g.length > 1e-4:
                parts.append(thicken_line_inward(g, xmin, xmax, ymin, ymax, WALL_THICKNESS))
    # Cerrar micro-costuras sub-milimétricas manteniendo esquinas rectas (mitre)
    # y recortar al bounding box original para no exceder nunca los límites exteriores
    from shapely.geometry import box as shapely_box
    bbox_clip = shapely_box(xmin, ymin, xmax, ymax)
    res = (
        unary_union(parts)
        .buffer(1e-3, join_style="mitre", cap_style="square")
        .buffer(-5e-4, join_style="mitre", cap_style="square")
        .intersection(bbox_clip)
        .simplify(1e-4, preserve_topology=True)
        .buffer(0)
    )
    return res


def shapely_to_manifolds(geom, z0: float, z1: float):
    """Extruye geometría Shapely (Polygon / MultiPolygon) a lista de manifold3d.Manifold."""
    height = z1 - z0
    if geom.is_empty or height <= 1e-6:
        return []
    geoms = list(geom.geoms) if hasattr(geom, "geoms") else [geom]
    manifolds = []
    for g in geoms:
        if g.geom_type != "Polygon" or g.area < 1e-6:
            continue
        tm = trimesh.creation.extrude_polygon(g, height=height)
        tm.apply_translation([0.0, 0.0, z0])
        if not tm.is_volume:
            tm.fix_normals()
        mf = manifold3d.Manifold(
            manifold3d.Mesh(
                vert_properties=np.asarray(tm.vertices, dtype=np.float32),
                tri_verts=np.asarray(tm.faces, dtype=np.uint32),
            )
        )
        if mf.volume() > 0:
            manifolds.append(mf)
    return manifolds


def manifold_to_trimesh(mf: manifold3d.Manifold) -> trimesh.Trimesh:
    mesh_data = mf.to_mesh()
    return trimesh.Trimesh(
        vertices=np.asarray(mesh_data.vert_properties)[:, :3],
        faces=np.asarray(mesh_data.tri_verts),
        process=False,
    )


def main():
    print("=== Reparación exacta de prueba de techos.stl ===\n")
    m = trimesh.load(INPUT_STL, process=True)
    xmin, ymin, zmin = m.bounds[0]
    xmax, ymax, zmax = m.bounds[1]
    print(f"Original: verts={len(m.vertices)}, faces={len(m.faces)}, wt={m.is_watertight}")
    print(f"Extents (m): {np.round(m.extents, 4).tolist()}")

    all_manifolds = []
    for idx in range(len(Z_LEVELS) - 1):
        z0, z1 = Z_LEVELS[idx], Z_LEVELS[idx + 1]
        if (z0, z1) == (0.03, 0.13):
            # Losa base: combinar Z=0.03 y Z=0.13 + huella de columnas/muros PB para que no floten
            pb_walls = get_wall_poly(m, 0.13, 2.13, xmin, xmax, ymin, ymax)
            poly = unary_union([get_horiz_poly(m, 0.03), get_horiz_poly(m, 0.13), pb_walls]).buffer(0)
        elif (z0, z1) == (2.83, 3.03):
            p2_walls = get_wall_poly(m, 3.03, 4.43, xmin, xmax, ymin, ymax)
            poly = unary_union([get_horiz_poly(m, 2.83), get_horiz_poly(m, 3.03), p2_walls]).buffer(0)
        elif (z0, z1) == (5.83, 6.03):
            poly = unary_union([get_horiz_poly(m, 5.83), get_horiz_poly(m, 6.03)]).buffer(0)
        elif (z0, z1) == (8.63, 8.83):
            # Techo superior: usar la huella exacta de Z=8.83 + las columnas de Z=[8.63, 8.83]
            # Se expanden 5mm (0.005m) las columnas para que suelden con el techo sin arista no-manifold
            cols = get_wall_poly(m, 8.63, 8.83, xmin, xmax, ymin, ymax).buffer(5e-3, join_style="mitre")
            from shapely.geometry import box as shapely_box
            cols = cols.intersection(shapely_box(xmin, ymin, xmax, ymax))
            poly = unary_union([get_horiz_poly(m, 8.83), cols]).buffer(0)
        else:
            poly = get_wall_poly(m, z0, z1, xmin, xmax, ymin, ymax)

        # Pequeño solapamiento en Z en interfaces internas para evitar aristas coplanares no-manifold
        z0_ext = z0 if idx == 0 else z0 - 1e-3
        z1_ext = z1 if idx == len(Z_LEVELS) - 2 else z1 + 1e-3
        mfs = shapely_to_manifolds(poly, z0_ext, z1_ext)
        print(f"  Z=[{z0:4.2f}, {z1:4.2f}]: {len(mfs)} sólidos extruidos")
        all_manifolds.extend(mfs)

    print("\nEjecutando unión booleana exacta con manifold3d...")
    combined = manifold3d.Manifold.batch_boolean(all_manifolds, manifold3d.OpType.Add)
    out_mesh = manifold_to_trimesh(combined)

    # Apoyar base en Z=0 y centrar XY en origen para comodidad en el laminador
    out_mesh.apply_translation([-out_mesh.bounds[0][0], -out_mesh.bounds[0][1], -out_mesh.bounds[0][2]])

    edges = out_mesh.edges_sorted
    _, counts = np.unique(edges, axis=0, return_counts=True)
    print("\n=== Verificación Post-Reparación ===")
    print(f"  Vertices: {len(out_mesh.vertices)}, Caras: {len(out_mesh.faces)}")
    print(f"  Watertight: {out_mesh.is_watertight} | Volume valid: {out_mesh.is_volume}")
    print(f"  Boundary edges: {np.sum(counts == 1)} | Non-manifold edges: {np.sum(counts > 2)}")
    print(f"  Extents 1:1: {np.round(out_mesh.extents, 4).tolist()}")

    exports = [
        ("prueba_de_techos_reparado_1_1.stl", 1.0),
        ("prueba_de_techos_1_100.stl", 10.0),
        ("prueba_de_techos_1_50.stl", 20.0),
    ]
    for fname, scale in exports:
        m_scaled = out_mesh.copy()
        if scale != 1.0:
            m_scaled.apply_scale(scale)
        p = os.path.join(OUT_DIR, fname)
        m_scaled.export(p)
        print(f"  -> Exportado {fname}: dims={np.round(m_scaled.extents, 2).tolist()} mm")


if __name__ == "__main__":
    main()
