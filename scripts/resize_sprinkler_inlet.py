"""
resize_sprinkler_inlet.py
=========================
Modifica el pico de entrada (inlet) de un aspersor Vortex Sprinkler de 3/4" a 1/2",
escalando solo la region cilindrica del pico sin alterar el resto del modelo.

Estrategia:
  1. Detectar automaticamente el cilindro del pico (el anillo interno mas pequenio
     en la seccion transversal a Z bajo).
  2. Escalar radialmente los vertices pertenecientes al pico desde su eje central,
     aplicando el factor de escala 1/2" / 3/4" = 0.6667 en XY.
  3. Exportar el STL modificado.

Dimensiones de referencia (NPT / BSP):
  3/4"  -> Diametro exterior rosca: ~26.44 mm -> radio 13.22 mm
  1/2"  -> Diametro exterior rosca: ~21.34 mm -> radio 10.67 mm
  Factor de escala radial: 10.67 / 13.22 = 0.8071

  (Para el diametro nominal del tubo, factor = 0.5/0.75 = 0.6667)

Uso:
  python resize_sprinkler_inlet.py --input Vortex_Sprinkler.stl --output Vortex_Sprinkler_half_inch.stl
  python resize_sprinkler_inlet.py --input <stl> --output <out.stl> [--pipe-cx X] [--pipe-cy Y] [--z-start Z] [--z-end Z] [--scale F]

Tags: stl, sprinkler, pipe, inlet, 3/4, 1/2, resize, npt, bsp, impresion3d, mesh
"""

import argparse
import sys
import numpy as np
import trimesh

# ─── Constantes de rosca (diametro exterior en mm) ────────────────────────────
THREAD_DIAM = {
    "3/4_NPT":  26.44,
    "3/4_BSP":  26.44,
    "1/2_NPT":  21.34,
    "1/2_BSP":  20.96,
}

# ─── Deteccion automatica del pico ────────────────────────────────────────────

def detect_pipe_inlet(mesh: trimesh.Trimesh, z_probe: float = 5.0, r_min: float = 4.0, r_max: float = 20.0):
    """
    Corta la malla a z_probe y devuelve (cx, cy, r_mean) del camino circular
    mas pequenio que cae dentro del rango r_min..r_max.

    Returns:
        (cx, cy, r_mean) si se encuentra, o None si no hay candidato.
    """
    section = mesh.section(plane_origin=[0, 0, z_probe], plane_normal=[0, 0, 1])
    if section is None:
        return None

    best = None
    for entity in section.entities:
        pts = section.vertices[entity.points]
        cx, cy = pts[:, 0].mean(), pts[:, 1].mean()
        r = np.sqrt((pts[:, 0] - cx) ** 2 + (pts[:, 1] - cy) ** 2)
        r_mean = r.mean()
        if r_min < r_mean < r_max:
            if best is None or r_mean < best[2]:
                best = (cx, cy, r_mean)
    return best


def auto_detect_z_extent(mesh: trimesh.Trimesh, cx: float, cy: float,
                          z_step: float = 0.5, r_min: float = 4.0, r_max: float = 20.0):
    """
    Recorre capas Z desde la base hasta encontrar donde desaparece el pico.
    Devuelve (z_start, z_end).
    """
    z_vals = mesh.vertices[:, 2]
    z_lo, z_hi = z_vals.min(), z_vals.max()
    z_start = z_lo
    z_end = z_lo

    for z in np.arange(z_lo + 0.1, z_hi, z_step):
        s = mesh.section(plane_origin=[cx, cy, z], plane_normal=[0, 0, 1])
        if s is None:
            continue
        found = False
        for entity in s.entities:
            pts = s.vertices[entity.points]
            ecx, ecy = pts[:, 0].mean(), pts[:, 1].mean()
            dist = np.sqrt((ecx - cx) ** 2 + (ecy - cy) ** 2)
            r = np.sqrt((pts[:, 0] - ecx) ** 2 + (pts[:, 1] - ecy) ** 2).mean()
            if dist < 5 and r_min < r < r_max:
                found = True
                break
        if found:
            z_end = z
        elif z > z_lo + 2 and not found:
            break  # el pico termino

    return z_start, z_end


# ─── Seleccion de vertices del pico ───────────────────────────────────────────

def select_pipe_vertices(vertices: np.ndarray, cx: float, cy: float,
                          r_inner_cutoff: float, z_start: float, z_end: float,
                          margin: float = 2.0) -> np.ndarray:
    """
    Selecciona los indices de vertices que pertenecen al pico.
    Criterio: dentro del rango Z del pico y a radio <= r_inner_cutoff + margin del eje.
    """
    r = np.sqrt((vertices[:, 0] - cx) ** 2 + (vertices[:, 1] - cy) ** 2)
    z = vertices[:, 2]
    mask = (z >= z_start - 0.1) & (z <= z_end + 0.5) & (r <= r_inner_cutoff + margin)
    return np.where(mask)[0]


# ─── Escalado radial del pico ─────────────────────────────────────────────────

def scale_pipe_radially(vertices: np.ndarray, pipe_idx: np.ndarray,
                         cx: float, cy: float, scale: float) -> np.ndarray:
    """
    Escala radialmente los vertices del pico alrededor de su eje (cx, cy).
    Solo se modifica X e Y; Z no cambia.
    """
    verts = vertices.copy()
    dx = verts[pipe_idx, 0] - cx
    dy = verts[pipe_idx, 1] - cy
    verts[pipe_idx, 0] = cx + dx * scale
    verts[pipe_idx, 1] = cy + dy * scale
    return verts


# ─── Main ─────────────────────────────────────────────────────────────────────

def main():
    parser = argparse.ArgumentParser(
        description="Redimensiona el pico de entrada de un aspersor de 3/4\" a 1/2\"."
    )
    parser.add_argument("--input",    required=True,  help="STL de entrada")
    parser.add_argument("--output",   required=True,  help="STL de salida modificado")
    parser.add_argument("--pipe-cx",  type=float,     help="Centro X del pico (auto si se omite)")
    parser.add_argument("--pipe-cy",  type=float,     help="Centro Y del pico (auto si se omite)")
    parser.add_argument("--z-start",  type=float,     help="Z inicio del pico (auto si se omite)")
    parser.add_argument("--z-end",    type=float,     help="Z fin del pico (auto si se omite)")
    parser.add_argument("--scale",    type=float,     default=None,
                        help="Factor de escala radial (default: 10.67/13.22 para 3/4->1/2 NPT)")
    parser.add_argument("--z-probe",  type=float,     default=5.0,
                        help="Z de prueba para deteccion automatica (default: 5)")
    parser.add_argument("--r-margin", type=float,     default=3.0,
                        help="Margen adicional en mm para incluir la pared del pico (default: 3)")
    parser.add_argument("--verbose",  action="store_true")
    args = parser.parse_args()

    # Factor de escala: radio 1/2 NPT / radio 3/4 NPT
    if args.scale is None:
        r_34 = THREAD_DIAM["3/4_NPT"] / 2  # 13.22 mm
        r_12 = THREAD_DIAM["1/2_NPT"] / 2  # 10.67 mm
        scale_factor = r_12 / r_34
    else:
        scale_factor = args.scale

    print(f"[→] Cargando: {args.input}")
    mesh = trimesh.load(args.input, force="mesh")
    print(f"    Vertices: {len(mesh.vertices):,} | Caras: {len(mesh.faces):,}")

    # Deteccion automatica del pico
    if args.pipe_cx is None or args.pipe_cy is None:
        print(f"[→] Detectando pico automaticamente en Z={args.z_probe}...")
        result = detect_pipe_inlet(mesh, z_probe=args.z_probe)
        if result is None:
            print("[ERROR] No se pudo detectar el pico. Use --pipe-cx y --pipe-cy manualmente.")
            sys.exit(1)
        pipe_cx, pipe_cy, pipe_r = result
        print(f"    Pico detectado: centro=({pipe_cx:.2f}, {pipe_cy:.2f}), R={pipe_r:.2f}mm, D={pipe_r*2:.2f}mm ({pipe_r*2/25.4:.4f}\")")
    else:
        pipe_cx, pipe_cy = args.pipe_cx, args.pipe_cy
        # Estimar radio del pico
        result = detect_pipe_inlet(mesh, z_probe=args.z_probe)
        pipe_r = result[2] if result else 10.0
        print(f"    Pico (manual): centro=({pipe_cx:.2f}, {pipe_cy:.2f})")

    # Extension Z del pico
    if args.z_start is None or args.z_end is None:
        print("[→] Determinando extension Z del pico...")
        z_start, z_end = auto_detect_z_extent(mesh, pipe_cx, pipe_cy)
        print(f"    Z del pico: {z_start:.2f} → {z_end:.2f} mm")
    else:
        z_start, z_end = args.z_start, args.z_end

    # Seleccionar vertices del pico
    r_cutoff = pipe_r + args.r_margin
    pipe_idx = select_pipe_vertices(mesh.vertices, pipe_cx, pipe_cy, r_cutoff, z_start, z_end)
    print(f"[→] Vertices del pico seleccionados: {len(pipe_idx):,} (R_cutoff={r_cutoff:.2f}mm)")

    if len(pipe_idx) == 0:
        print("[ERROR] No se seleccionaron vertices del pico. Revise los parametros.")
        sys.exit(1)

    # Escalar
    print(f"[→] Escalando radialmente: factor={scale_factor:.6f} ({scale_factor*100:.2f}%)")
    print(f"    3/4\" NPT ({THREAD_DIAM['3/4_NPT']:.2f}mm ext) → 1/2\" NPT ({THREAD_DIAM['1/2_NPT']:.2f}mm ext)")
    new_verts = scale_pipe_radially(mesh.vertices, pipe_idx, pipe_cx, pipe_cy, scale_factor)

    # Crear malla modificada
    new_mesh = trimesh.Trimesh(vertices=new_verts, faces=mesh.faces, process=False)

    # Exportar
    print(f"[→] Guardando: {args.output}")
    new_mesh.export(args.output)
    print(f"[✓] Archivo guardado exitosamente.")

    # Verificacion
    print("\n=== VERIFICACION ===")
    s = new_mesh.section(plane_origin=[pipe_cx, pipe_cy, args.z_probe], plane_normal=[0, 0, 1])
    if s:
        for entity in s.entities:
            pts = s.vertices[entity.points]
            ecx, ecy = pts[:, 0].mean(), pts[:, 1].mean()
            dist = np.sqrt((ecx - pipe_cx) ** 2 + (ecy - pipe_cy) ** 2)
            r = np.sqrt((pts[:, 0] - ecx) ** 2 + (pts[:, 1] - ecy) ** 2).mean()
            if dist < 5 and 3 < r < 15:
                print(f"  Pico modificado: R={r:.3f}mm, D={r*2:.3f}mm ({r*2/25.4:.4f}\")")


if __name__ == "__main__":
    main()
