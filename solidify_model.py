import bpy, math, struct, sys
from pathlib import Path
from mathutils import Vector, Matrix

args=sys.argv[sys.argv.index('--')+1:] if '--' in sys.argv else sys.argv[1:]
source = Path(args[0])
dest = Path(args[1])
scale = float(args[2]) if len(args) > 2 else 0.008
thickness = float(args[3]) if len(args) > 3 else 0.8

bpy.ops.object.select_all(action='SELECT')
bpy.ops.object.delete(use_global=False)
bpy.ops.import_scene.gltf(filepath=str(source))
objects = [obj for obj in bpy.context.scene.objects if obj.type == 'MESH']
if not objects:
    raise RuntimeError('No se encontraron mallas en el GLB')

world_vertices = [obj.matrix_world @ vertex.co for obj in objects for vertex in obj.data.vertices]
minimum = Vector(tuple(min(v[i] for v in world_vertices) for i in range(3)))
maximum = Vector(tuple(max(v[i] for v in world_vertices) for i in range(3)))
print('SOURCE_SIZE', tuple(maximum - minimum), 'OBJECTS', len(objects), flush=True)

for obj in objects:
    original_matrix = obj.matrix_world.copy()
    obj.data = obj.data.copy()
    for vertex in obj.data.vertices:
        vertex.co = (original_matrix @ vertex.co - minimum) * scale
    obj.matrix_world.identity()
    obj.parent = None
    obj.matrix_world = Matrix.Identity(4)
    pre_radius=max((vertex.co.length for vertex in obj.data.vertices), default=0.0)
    if pre_radius>500:
        print('PRE_OUTLIER_OBJ',obj.name,'radius',pre_radius,flush=True)
    modifier = obj.modifiers.new('Printable shell', 'SOLIDIFY')
    modifier.thickness = thickness
    modifier.offset = 0.0
    modifier.use_even_offset = False
    modifier.use_quality_normals = False
    bpy.context.view_layer.objects.active = obj
    obj.select_set(True)
    bpy.ops.object.modifier_apply(modifier=modifier.name)
    obj.select_set(False)
    if obj.data.vertices:
        radius=max(vertex.co.length for vertex in obj.data.vertices)
        if radius>500:
            print('OUTLIER_OBJ',obj.name,'radius',radius,'parent',obj.parent.name if obj.parent else None,flush=True)

tri_count = 0
dest.parent.mkdir(parents=True, exist_ok=True)
with open(dest, 'wb') as out:
    out.write(b'OpenSKP shell thickness, openings preserved'.ljust(80, b'\0'))
    out.write(struct.pack('<I', 0))
    count = 0
    for obj in objects:
        mesh = obj.data
        mesh.calc_loop_triangles()
        for tri in mesh.loop_triangles:
            pts = [obj.matrix_world @ mesh.vertices[i].co for i in tri.vertices]
            normal = (pts[1] - pts[0]).cross(pts[2] - pts[0])
            if normal.length_squared > 0:
                normal.normalize()
            else:
                normal = Vector((0.0, 0.0, 0.0))
            values = tuple(normal) + tuple(pts[0]) + tuple(pts[1]) + tuple(pts[2])
            out.write(struct.pack('<12fH', *values, 0))
            count += 1
    out.seek(80)
    out.write(struct.pack('<I', count))
print('EXPORTED_TRIANGLES', count, 'OUTPUT', str(dest), flush=True)