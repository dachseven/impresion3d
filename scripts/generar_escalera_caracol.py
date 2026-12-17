"""
Generador 3D parametrico y 100% watertight (manifold3d) de la escalera caracol
a partir de las medidas exactas del plano 'escalera sistemas.dwg'.

Medidas reales extraidas del DWG (en mm):
- Columna central: radio = 75.0 mm (D = 150 mm), altura = 3300 mm
- 17 escalones radiales (sentido antihorario desde 0 deg):
  - Angulo por escalon: 26.4444 deg (total ~449.55 deg)
  - Radio interior: 75.0 mm | Radio exterior: 675.0 mm (D = 1350 mm)
  - Paso vertical (contrahuella): 150.0 mm por escalon
  - Huella: 30.0 mm espesor | Mensula/estructura inferior: 70.0 mm espesor (575 mm largo)
- Baranda helicoidal:
  - 17 postes verticales en cada escalon (angulo central del escalon, r = 662.5 mm)
  - Radio poste real: 12.5 mm (reforzado para impresion FDM a escala 1:25)
  - Altura baranda sobre escalon: 750.0 mm al eje del pasamano (900 mm en escalon 1)
  - Radio pasamano real: 25.0 mm (D = 50 mm)
"""

import math
import os
import numpy as np
import manifold3d as m3d
import trimesh


def make_sector_prism(r_in: float, r_out: float, a0_deg: float, a1_deg: float,
                      z_bot: float, z_top: float, arc_segs: int = 16) -> m3d.Manifold:
    """Crea un prisma en forma de sector anular cerrado entre z_bot y z_top."""
    angles = np.linspace(math.radians(a0_deg), math.radians(a1_deg), arc_segs + 1)
    poly = []
    # Arco exterior (a0 -> a1)
    for a in angles:
        poly.append((r_out * math.cos(a), r_out * math.sin(a)))
    # Arco interior (a1 -> a0)
    for a in reversed(angles):
        poly.append((r_in * math.cos(a), r_in * math.sin(a)))

    cs = m3d.CrossSection([poly])
    height = z_top - z_bot
    solid = m3d.Manifold.extrude(cs, height)
    if z_bot != 0.0:
        solid = solid.translate((0.0, 0.0, z_bot))
    return solid


def make_cylinder_between(p0: np.ndarray, p1: np.ndarray, radius: float, segs: int = 20) -> m3d.Manifold:
    """Crea un cilindro cerrado entre dos puntos 3D p0 y p1."""
    vec = p1 - p0
    length = float(np.linalg.norm(vec))
    if length < 1e-6:
        return m3d.Manifold()
    cyl = m3d.Manifold.cylinder(length, radius, radius, segs)
    # Orientar eje Z hacia vec
    z_axis = np.array([0.0, 0.0, 1.0])
    direction = vec / length
    dot = float(np.clip(np.dot(z_axis, direction), -1.0, 1.0))
    if abs(dot - 1.0) < 1e-7:
        pass
    elif abs(dot + 1.0) < 1e-7:
        cyl = cyl.rotate((180.0, 0.0, 0.0))
    else:
        axis = np.cross(z_axis, direction)
        axis = axis / np.linalg.norm(axis)
        angle_deg = math.degrees(math.acos(dot))
        # Rodrigues / rotation matrix via 3x4 affine
        rad = math.radians(angle_deg)
        ux, uy, uz = axis
        c, s = math.cos(rad), math.sin(rad)
        t = 1.0 - c
        mat = np.array([
            [t*ux*ux + c,    t*ux*uy - s*uz, t*ux*uz + s*uy, p0[0]],
            [t*ux*uy + s*uz, t*uy*uy + c,    t*uy*uz - s*ux, p0[1]],
            [t*ux*uz - s*uy, t*uy*uz + s*ux, t*uz*uz + c,    p0[2]],
        ], dtype=np.float64)
        return cyl.transform(mat)
    return cyl.translate((float(p0[0]), float(p0[1]), float(p0[2])))


def make_helix_tube(points: list[np.ndarray], radius: float, ring_segs: int = 20) -> m3d.Manifold:
    """Construye un tubo cerrado continuo a lo largo de una polilinea 3D con tapas esfericas."""
    # Construimos uniendo segmentos cilindricos + esferas en cada vertice para union 100% manifold sin auto-intersecciones
    parts = []
    for i in range(len(points)):
        sph = m3d.Manifold.sphere(radius, ring_segs).translate(tuple(float(v) for v in points[i]))
        parts.append(sph)
        if i < len(points) - 1:
            parts.append(make_cylinder_between(points[i], points[i + 1], radius, ring_segs))
    return m3d.Manifold.batch_boolean(parts, m3d.OpType.Add)


def build_spiral_staircase(scale: float = 1.0 / 25.0,
                           min_post_radius_mm: float = 0.75,
                           min_rail_radius_mm: float = 1.15) -> m3d.Manifold:
    """
    Construye la escalera caracol completa a la escala indicada.
    Por defecto scale = 1/25 (~54 x 54 x 144 mm).
    """
    # Parametros reales del DWG (mm)
    num_steps = 17
    col_r = 75.0 * scale
    col_h = 3300.0 * scale

    step_r_out = 675.0 * scale
    step_ang = 26.444444  # grados por escalon
    riser_h = 150.0 * scale
    tread_h = 30.0 * scale
    bracket_h = 70.0 * scale
    bracket_r_out = 650.0 * scale  # 575 mm desde r=75 -> 650 mm (25 mm de vuelo de huella)

    # Radio de postes y pasamano (con minimo imprimible en FDM)
    post_r = max(12.5 * scale, min_post_radius_mm)
    rail_r = max(25.0 * scale, min_rail_radius_mm)
    post_orbit_r = 662.5 * scale  # apoyado firmemente dentro del borde exterior (675*scale)
    rail_height_above_tread = 750.0 * scale  # 900 - 150 = 750 mm en plano

    # Solape minimo para fusion booleana limpia sin caras coplanares
    eps = 0.15

    solids = []

    # 1. Columna central (desde z=0 hasta col_h) + tapa redondeada/plana limpia
    col = m3d.Manifold.cylinder(col_h, col_r, col_r, 48)
    solids.append(col)

    # 2. 17 Escalones (huella + mensula inferior)
    for i in range(num_steps):
        a0 = i * step_ang
        a1 = (i + 1) * step_ang
        z_top = (i + 1) * riser_h
        z_tread_bot = z_top - tread_h
        z_bracket_bot = z_tread_bot - bracket_h

        # Huella superior (penetra ligeramente en la columna para union limpia)
        tread = make_sector_prism(col_r - eps, step_r_out, a0, a1,
                                  z_tread_bot, z_top, arc_segs=14)
        solids.append(tread)

        # Mensula / estructura inferior (penetra en columna y en huella)
        # Un poco mas angosta angularmente o igual que el sector
        bracket = make_sector_prism(col_r - eps, bracket_r_out, a0 + 1.0, a1 - 1.0,
                                    z_bracket_bot, z_tread_bot + eps, arc_segs=12)
        solids.append(bracket)

    # 3. Postes verticales + brida de base en cada escalon
    rail_points = []
    for i in range(num_steps):
        a_mid = (i + 0.5) * step_ang
        rad = math.radians(a_mid)
        px = post_orbit_r * math.cos(rad)
        py = post_orbit_r * math.sin(rad)
        z_tread_top = (i + 1) * riser_h
        z_rail = z_tread_top + rail_height_above_tread

        # Poste vertical (penetra ligeramente en huella y en pasamano)
        post = make_cylinder_between(
            np.array([px, py, z_tread_top - eps]),
            np.array([px, py, z_rail]),
            post_r,
            segs=16
        )
        solids.append(post)

        # Brida/collarin en la base del poste (como en el plano de elevacion)
        flange_h = max(0.8, 25.0 * scale)
        flange = m3d.Manifold.cylinder(flange_h + eps, post_r * 1.45, post_r * 1.25, 16)
        flange = flange.translate((px, py, z_tread_top - eps))
        solids.append(flange)

    # 4. Pasamano helicoidal continuo (desde inicio de escalon 1 hasta fin de escalon 17)
    # Puntos densos a lo largo de la helice
    a_start = 0.5 * step_ang
    a_end = (num_steps - 0.5) * step_ang
    z_start = riser_h + rail_height_above_tread
    z_end = num_steps * riser_h + rail_height_above_tread

    helix_samples = num_steps * 10
    for k in range(helix_samples + 1):
        t = k / helix_samples
        ang_deg = a_start + t * (a_end - a_start)
        ang_rad = math.radians(ang_deg)
        z = z_start + t * (z_end - z_start)
        rail_points.append(np.array([
            post_orbit_r * math.cos(ang_rad),
            post_orbit_r * math.sin(ang_rad),
            z
        ]))

    rail = make_helix_tube(rail_points, rail_r, ring_segs=18)
    solids.append(rail)

    # Union booleana total
    print(f"Uniendo {len(solids)} solidos con manifold3d...")
    combined = m3d.Manifold.batch_boolean(solids, m3d.OpType.Add)
    return combined


def manifold_to_trimesh(mf: m3d.Manifold) -> trimesh.Trimesh:
    mesh = mf.to_mesh()
    verts = np.array(mesh.vert_properties[:, :3], dtype=np.float64)
    faces = np.array(mesh.tri_verts, dtype=np.int64)
    tm = trimesh.Trimesh(vertices=verts, faces=faces, process=True)
    return tm


if __name__ == "__main__":
    os.makedirs("work_model", exist_ok=True)
    mf = build_spiral_staircase(scale=1.0 / 25.0)
    tm = manifold_to_trimesh(mf)

    out_path = os.path.abspath("escalera_caracol_1_25.stl")
    tm.export(out_path)

    print("Exportado:", out_path)
    print("Watertight:", tm.is_watertight)
    print("Volume (mm3):", round(tm.volume, 3))
    print("Vertices:", len(tm.vertices), "| Faces:", len(tm.faces))
    print("Bounds (mm):", np.round(tm.bounds, 3).tolist())
    ext = tm.extents
    print(f"Dimensions (X x Y x Z): {ext[0]:.2f} x {ext[1]:.2f} x {ext[2]:.2f} mm")
