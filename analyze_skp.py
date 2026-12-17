from pathlib import Path
import json, sys
from openskp import SkpFile
from openskp.export import glb, stl
from collections import Counter
import numpy as np

source = Path(sys.argv[1])
out = Path(sys.argv[2])
out.mkdir(parents=True, exist_ok=True)
print('Opening SKP...', flush=True)
f = SkpFile.open(source)
model = f.parse()
print('VERSION', model.version, flush=True)
print('LAYERS', [(getattr(x, 'name', ''), getattr(x, 'visible', None)) for x in model.layers], flush=True)
print('UNITS', model.units, 'DIMENSIONS', getattr(model, 'dimensions', None), flush=True)
print('DEFINITIONS', len(model.definitions), 'VERTICES', sum(len(d.vertices) for d in model.definitions.values()), 'FACES', sum(len(d.faces) for d in model.definitions.values()), flush=True)
print('Building scene...', flush=True)
scene = f.build_scene()
print('PRIMITIVES', len(scene.glb_primitives), flush=True)
coords=[]
for p in scene.glb_primitives:
    positions = getattr(p, 'positions', None)
    if positions is not None and len(positions):
        coords.append(np.asarray(positions, dtype=float).reshape(-1,3))
if coords:
    xyz=np.concatenate(coords, axis=0)
    print('BOUNDS_MODEL_UNITS', xyz.min(0).tolist(), xyz.max(0).tolist(), flush=True)
print('Exporting preview and 1:125 STL (meter model units -> mm, factor 8)...', flush=True)
glb.export(f, str(out/'model_preview.glb'), units='mm')
stl.export(scene, out/'model_1_125.stl', binary=True, scale=8.0)
print('Loading STL for mesh checks...', flush=True)
import trimesh
mesh=trimesh.load(out/'model_1_125.stl', force='mesh', process=True)
edge_counts=np.bincount(mesh.edges_unique_inverse)
parts=mesh.split(only_watertight=False)
print('STL_BOUNDS_MM', mesh.bounds.tolist(), 'SIZE_MM', mesh.extents.tolist(), flush=True)
print('TRIANGLES', len(mesh.faces), 'VERTICES_WELDED', len(mesh.vertices), 'COMPONENTS', len(parts), flush=True)
print('WATERTIGHT', mesh.is_watertight, 'BOUNDARY_EDGES', int(np.count_nonzero(edge_counts==1)), 'NONMANIFOLD_EDGES', int(np.count_nonzero(edge_counts>2)), flush=True)
print('LARGEST_COMPONENTS (faces, watertight, boundary_edges):', flush=True)
for part in sorted(parts, key=lambda item: len(item.faces), reverse=True)[:12]:
    counts=np.bincount(part.edges_unique_inverse)
    print(len(part.faces), part.is_watertight, int(np.count_nonzero(counts==1)), flush=True)
print('GLB_DONE STL_DONE', flush=True)
