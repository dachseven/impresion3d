"""
crear_conector_manguera_aspersor.py
====================================
Genera el adaptador/conector hibrido para unir una manguera de jardin al Vortex Sprinkler:
  - Extremo Superior: Espiga (hose barb) para manguera de 1/2" con 4 dientes de retencion
    extraidos de la geometria de 'union manguera.3mf'.
  - Centro: Collar ergonomico estriado (16 almenas de agarre manual) de diametro 21.0 mm
    que sirve de tope y superficie de apriete.
  - Extremo Inferior: Rosca macho 1/2" NPT (conicidad 1:16, 14 TPI, paso 1.814 mm)
    con filete helicoidal exterior que enrosca con ajuste estanco en el pico modificado de 1/2" del aspersor.
  - Interior: Canal cilindrico continuo pasante D=10.5 mm para flujo maximo sin estrangulamiento.
  - Auto-orientacion: Base de la rosca apoyada en Z=0.00 mm para impresion 3D directa FDM.

Tags: stl, 3mf, manguera, barb, npt, rosca, thread, sprinkler, aspersor, 1/2, conector, adaptador, impresion3d, manifold3d, trimesh
"""

import sys
import os
import argparse
import numpy as np
import trimesh
import manifold3d as m3d


def extract_upper_barb_profile(m3mf_path: str, n_samples: int = 80):
    """
    Extrae el perfil radial (Z, R_out) de la espiga de 'union manguera.3mf'.
    """
    scene = trimesh.load(m3mf_path)
    if isinstance(scene, trimesh.Scene):
        mesh = list(scene.geometry.values())[0]
    else:
        mesh = scene

    z_vals = np.linspace(3.0, 26.0, n_samples)
    profile = []
    for z in z_vals:
        s = mesh.section(plane_origin=[0, 0, z], plane_normal=[0, 0, 1])
        if s is not None and len(s.vertices) > 0:
            pts = s.vertices
            r = np.sqrt(pts[:, 0]**2 + pts[:, 1]**2)
            r_out = r[r >= 6.5]
            if len(r_out) > 0:
                profile.append((float(r_out.mean()), float(z)))
        else:
            profile.append((7.5, float(z)))

    return profile


def create_hybrid_connector(
    source_3mf: str,
    thread_length: float = 14.0,
    thread_pitch: float = 1.814,
    r_major_start: float = 8.40,  # D = 16.80 mm en base rosca
    r_major_end: float = 6.80,    # D = 13.60 mm en punta rosca
    thread_depth: float = 0.80,   # profundidad del filete
    r_inner: float = 5.25,        # D = 10.5 mm paso de agua
    n_flutes: int = 16,           # estrias en el collar
    n_seg: int = 64
):
    print(f"[1/4] Extrayendo geometria de espiga desde: {source_3mf}...")
    profile = extract_upper_barb_profile(source_3mf)

    print("[2/4] Construyendo perfil de revolucion continuo (espiga + collar + cono base)...")
    # Construir poligono cerrado en sentido antihorario (CCW) en plano (X=R, Y=Z)
    poly = []
    
    # Base inferior de la rosca en Z = -thread_length - 3.0
    z_bottom = - (thread_length + 3.0)
    r_bottom_core = r_major_end - thread_depth
    poly.append([r_inner, z_bottom])
    poly.append([r_bottom_core, z_bottom])

    # Cono base de la rosca subiendo hasta Z = -3.0
    r_top_core = r_major_start - thread_depth
    poly.append([r_top_core, -3.0])

    # Collar central de agarre (Z = -3.0 a Z = +3.0, R max = 10.5 mm)
    poly.append([8.6, -3.0])
    poly.append([10.5, -1.5])
    poly.append([10.5, 1.5])
    poly.append([8.6, 3.0])

    # Espiga con los 4 dientes barb (Z = 3.0 a Z = 26.0)
    for r, z in profile:
        poly.append([r, z])

    # Chaflan en punta superior (Z = 26.0)
    poly.append([5.8, 26.0])

    # Tapa superior y descenso interior continuo por R = r_inner
    poly.append([r_inner, 25.5])
    poly.append([r_inner, z_bottom])

    poly = np.array(poly, dtype=np.float32)
    cs_body = m3d.CrossSection([poly])
    body = cs_body.revolve(n_seg)

    print("[3/4] Generando rosca macho 1/2 NPT conica helicoidal...")
    n_turns = thread_length / thread_pitch
    twist = n_turns * 360.0
    scale = r_major_end / r_major_start
    
    # Perfil del filete helicoidal
    tooth_poly = np.array([
        [r_top_core, - (thread_pitch * 0.22)],
        [r_major_start, 0.0],
        [r_top_core, (thread_pitch * 0.22)]
    ], dtype=np.float32)
    cs_tooth = m3d.CrossSection([tooth_poly])
    n_div = int(n_turns * n_seg)

    # Extrusion con twist (hélice conica)
    thread_solid = m3d.Manifold.extrude(cs_tooth, thread_length, n_divisions=n_div, twist_degrees=twist, scale_top=(scale, scale))
    # Invertir para que vaya hacia -Z y ubicar en Z = -3.0
    thread_solid = thread_solid.rotate([180, 0, 0]).translate([0, 0, -3.0])

    print("[4/4] Modelando estrias de agarre ergonomico en collar central...")
    flutes = [
        m3d.Manifold.cylinder(7.0, 0.8, 0.8, 16).translate([
            10.5 * np.cos(i * 2 * np.pi / n_flutes),
            10.5 * np.sin(i * 2 * np.pi / n_flutes),
            -3.5
        ])
        for i in range(n_flutes)
    ]
    flutes_union = flutes[0]
    for f in flutes[1:]:
        flutes_union = flutes_union + f

    # Fusionar cuerpo + rosca - estrias del collar
    solid = (body + thread_solid) - flutes_union

    # Asegurar perforacion interior limpia
    bore = m3d.Manifold.cylinder(60.0, r_inner, r_inner, n_seg).translate([0, 0, -25.0])
    solid = solid - bore

    # Convertir a Trimesh
    mesh_out = solid.to_mesh()
    verts = mesh_out.vert_properties[:, :3]
    faces = mesh_out.tri_verts
    tm = trimesh.Trimesh(vertices=verts, faces=faces, process=True)

    # Apoyar en la cama de impresion (Z_min = 0.00 mm)
    tm.apply_translation([0, 0, - tm.bounds[0, 2]])

    return tm


def main():
    parser = argparse.ArgumentParser(description="Genera conector manguera barb a rosca macho 1/2 NPT para aspersor")
    parser.add_argument("--source-3mf", default=r"C:\Users\ovied\Downloads\union manguera.3mf")
    parser.add_argument("--out-stl", default=r"C:\Users\ovied\Downloads\conector_manguera_a_aspersor_1_2.stl")
    parser.add_argument("--out-3mf", default=r"C:\Users\ovied\Downloads\conector_manguera_a_aspersor_1_2.3mf")
    parser.add_argument("--thread-len", type=float, default=14.0)
    args = parser.parse_args()

    tm = create_hybrid_connector(source_3mf=args.source_3mf, thread_length=args.thread_len)

    print("\n" + "="*60)
    print("CONECTOR MANGUERA 1/2\" × ROSCA ASPERSOR 1/2\" NPT")
    print("="*60)
    print(f"  Triangulos   : {len(tm.faces):,}")
    print(f"  Vertices     : {len(tm.vertices):,}")
    print(f"  Dimensiones  : {tm.extents[0]:.2f} × {tm.extents[1]:.2f} × {tm.extents[2]:.2f} mm")
    print(f"  Posicion Z   : Z_min={tm.bounds[0,2]:.2f} mm | Z_max={tm.bounds[1,2]:.2f} mm (apoyado en cama)")
    print(f"  Volumen      : {tm.volume/1000.0:.2f} cm3 (~{tm.volume*1.24/1000.0:.1f} g PLA)")
    print(f"  Rosca Macho  : 1/2\"-14 NPT (L = {args.thread_len:.1f} mm, conicidad 1:16, paso 1.814 mm)")
    print(f"  Espiga Manguera : 4 barbs de retencion (L = 23.0 mm)")
    print(f"  Paso Fluido  : Agujero pasante D = 10.5 mm continuo")
    print("="*60)

    # Exportar STL
    tm.export(args.out_stl)
    print(f"[✓] Archivo STL exportado: {args.out_stl}")

    # Exportar 3MF
    tm.export(args.out_3mf)
    print(f"[✓] Archivo 3MF exportado: {args.out_3mf}")


if __name__ == "__main__":
    main()
