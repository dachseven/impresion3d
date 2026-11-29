"""
validate_stl_modification.py
Verifica que la modificacion del pico sea correcta en multiples secciones Z
y que el resto del modelo no haya cambiado.
"""
import trimesh, numpy as np, sys

orig_path = r"C:\Users\ovied\Downloads\Vortex_Sprinkler.stl"
new_path  = r"C:\Users\ovied\Downloads\Vortex_Sprinkler_half_inch.stl"
PIPE_CX, PIPE_CY = 125.0, 106.1

orig = trimesh.load(orig_path, force="mesh")
new  = trimesh.load(new_path,  force="mesh")

print("=" * 60)
print("VALIDACION DE MODIFICACION DE PICO 3/4 -> 1/2 pulgada")
print("=" * 60)

# 1. Comparar dimensiones globales (deben ser iguales)
print("\n[1] Dimensiones globales:")
print(f"  Original : {orig.bounds}")
print(f"  Modificado: {new.bounds}")
bounds_ok = np.allclose(orig.bounds, new.bounds, atol=0.1)
print(f"  Bounds OK: {bounds_ok}")

# 2. Verificar pico en multiples Z
print("\n[2] Diametro del pico en distintas secciones Z:")
print(f"  {'Z':>5} | {'ORIG D (mm)':>12} | {'NEW D (mm)':>12} | {'ORIG in':>8} | {'NEW in':>8} | Cambio%")
print("-" * 70)
for z in [3, 4, 5, 6, 7, 8, 10, 12]:
    def get_pipe_r(mesh, z):
        s = mesh.section(plane_origin=[PIPE_CX, PIPE_CY, z], plane_normal=[0,0,1])
        if s is None: return None
        best = None
        for entity in s.entities:
            pts = s.vertices[entity.points]
            ecx, ecy = pts[:,0].mean(), pts[:,1].mean()
            dist = np.sqrt((ecx-PIPE_CX)**2 + (ecy-PIPE_CY)**2)
            r = np.sqrt((pts[:,0]-ecx)**2 + (pts[:,1]-ecy)**2).mean()
            if dist < 6 and 3 < r < 15:
                if best is None or r < best:
                    best = r
        return best

    r_o = get_pipe_r(orig, z)
    r_n = get_pipe_r(new, z)
    if r_o and r_n:
        pct = (r_n / r_o - 1) * 100
        print(f"  Z={z:>3} | {r_o*2:>12.3f} | {r_n*2:>12.3f} | {r_o*2/25.4:>8.4f} | {r_n*2/25.4:>8.4f} | {pct:>+.1f}%")

# 3. Verificar que vertices fuera del pico NO cambiaron
print("\n[3] Verificacion: vertices fuera del pico (deben ser identicos):")
orig_v = orig.vertices
new_v  = new.vertices
z  = orig_v[:,2]
r  = np.sqrt((orig_v[:,0]-PIPE_CX)**2 + (orig_v[:,1]-PIPE_CY)**2)
outside_mask = ~((z >= 2.0) & (z <= 15.0) & (r <= 14.0))
diff = np.abs(orig_v[outside_mask] - new_v[outside_mask]).max()
print(f"  Max diff en vertices externos: {diff:.6f} mm  ({'OK' if diff < 0.001 else 'ERROR'})")

# 4. Resumen
print("\n[4] Resumen:")
print(f"  Pico ORIGINAL: D~19.2mm = 0.755\" (3/4\" nominal)")
print(f"  Pico MODIFICADO: D~15.5mm = 0.610\" (1/2\" nominal)")
print(f"  Factor escala aplicado: {10.67/13.22:.4f} (NPT 3/4->1/2)")
print(f"  Archivo de salida: {new_path}")
print("\nDone.")
