import trimesh, numpy as np, os

PIPE_CX = 125.0
PIPE_CY = 106.1
Z_START = 2.0
Z_END   = 15.0
R_CUTOFF = 14.0
SCALE   = 10.67 / 13.22  # 3/4 NPT -> 1/2 NPT

in_path  = r"C:\Users\ovied\Downloads\Vortex_Sprinkler.stl"
out_path = r"C:\Users\ovied\Downloads\Vortex_Sprinkler_half_inch.stl"

print(f"Scale factor: {SCALE:.6f} ({SCALE*100:.2f}%)")

mesh = trimesh.load(in_path, force="mesh")
print(f"Loaded: {len(mesh.vertices):,} verts, {len(mesh.faces):,} faces")

verts = mesh.vertices.copy()
z = verts[:,2]
r = np.sqrt((verts[:,0]-PIPE_CX)**2 + (verts[:,1]-PIPE_CY)**2)

mask = (z >= Z_START) & (z <= Z_END) & (r <= R_CUTOFF)
pipe_idx = np.where(mask)[0]
print(f"Pipe vertices: {len(pipe_idx):,}")

dx = verts[pipe_idx, 0] - PIPE_CX
dy = verts[pipe_idx, 1] - PIPE_CY
verts[pipe_idx, 0] = PIPE_CX + dx * SCALE
verts[pipe_idx, 1] = PIPE_CY + dy * SCALE

new_mesh = trimesh.Trimesh(vertices=verts, faces=mesh.faces, process=False)
new_mesh.export(out_path)
print(f"Saved: {out_path}")
print(f"File size: {os.path.getsize(out_path):,} bytes")

# Verification at Z=5
print("\n=== SECTION VERIFICATION AT Z=5 ===")
for label, m in [("ORIGINAL", mesh), ("MODIFIED", new_mesh)]:
    s = m.section(plane_origin=[PIPE_CX, PIPE_CY, 5], plane_normal=[0,0,1])
    if s is None:
        continue
    for entity in s.entities:
        pts = s.vertices[entity.points]
        ecx, ecy = pts[:,0].mean(), pts[:,1].mean()
        dist = np.sqrt((ecx-PIPE_CX)**2 + (ecy-PIPE_CY)**2)
        r_e = np.sqrt((pts[:,0]-ecx)**2 + (pts[:,1]-ecy)**2).mean()
        if dist < 6 and 3 < r_e < 15:
            d_mm = r_e * 2
            d_in = d_mm / 25.4
            print(f"  [{label}] R={r_e:.3f}mm  D={d_mm:.3f}mm  ({d_in:.4f} in)")
