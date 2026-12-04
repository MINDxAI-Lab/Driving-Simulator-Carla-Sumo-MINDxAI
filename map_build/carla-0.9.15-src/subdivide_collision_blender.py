"""Blender helper for fix_terrain_collision.py (run headless, not inside UE).

Splits every triangle of the input FBX into n*n smaller triangles (barycentric grid) so
that no edge is longer than L metres, and writes the result as a single-mesh FBX.
The surface does not move: every new vertex lies on its original (planar) triangle.

Usage: blender -b --python subdivide_collision_blender.py -- in.fbx out.fbx L
"""
import bpy, sys, math
import numpy as np

a = sys.argv[sys.argv.index('--') + 1:]
src, dst, L = a[0], a[1], float(a[2])
bpy.ops.wm.read_factory_settings(use_empty=True)
bpy.ops.import_scene.fbx(filepath=src)

verts, faces, vid = [], [], {}
n_in = 0


def add(p):
    k = (round(p[0], 4), round(p[1], 4), round(p[2], 4))
    i = vid.get(k)
    if i is None:
        i = len(verts)
        vid[k] = i
        verts.append(tuple(p))
    return i


for ob in [o for o in bpy.data.objects if o.type == 'MESH']:
    mw = ob.matrix_world
    me = ob.data
    me.calc_loop_triangles()
    V = np.array([tuple(mw @ v.co) for v in me.vertices])
    for t in me.loop_triangles:
        n_in += 1
        A, B, C = V[t.vertices[0]], V[t.vertices[1]], V[t.vertices[2]]
        n = max(1, int(math.ceil(max(np.linalg.norm(A - B), np.linalg.norm(B - C), np.linalg.norm(C - A)) / L)))
        idx = {}
        for i in range(n + 1):
            for j in range(n + 1 - i):
                idx[(i, j)] = add((A * i + B * j + C * (n - i - j)) / n)
        for i in range(n):
            for j in range(n - i):
                faces.append((idx[(i, j)], idx[(i + 1, j)], idx[(i, j + 1)]))
                if i + j < n - 1:
                    faces.append((idx[(i + 1, j)], idx[(i + 1, j + 1)], idx[(i, j + 1)]))

nm = bpy.data.meshes.new("Collision")
nm.from_pydata(verts, [], faces)
nm.update()
no = bpy.data.objects.new("Collision", nm)
bpy.context.collection.objects.link(no)
for o in list(bpy.data.objects):
    if o is not no:
        bpy.data.objects.remove(o, do_unlink=True)
no.select_set(True)
bpy.context.view_layer.objects.active = no
bpy.ops.export_scene.fbx(filepath=dst, use_selection=True, object_types={'MESH'}, mesh_smooth_type='FACE', add_leaf_bones=False)
print("SUBDIV_DONE tris %d -> %d, verts %d" % (n_in, len(faces), len(verts)))
