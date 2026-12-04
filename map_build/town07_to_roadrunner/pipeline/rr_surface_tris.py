import bpy, sys, json
a = sys.argv[sys.argv.index('--') + 1:]
bpy.ops.wm.read_factory_settings(use_empty=True); bpy.ops.import_scene.fbx(filepath=a[0])
tris = []
for ob in bpy.data.objects:
    if ob.type != 'MESH' or ob.name.startswith(("town7_cut", "Landscape")): continue
    me = ob.data
    names = [m.name.split('.')[0] if m else "" for m in me.materials]
    if "Grass1" not in names: continue
    gi = [i for i, n in enumerate(names) if n == "Grass1"]
    me.calc_loop_triangles(); mw = ob.matrix_world
    for t in me.loop_triangles:
        if t.material_index not in gi: continue
        tris.append([list((mw @ me.vertices[v].co)[:2]) for v in t.vertices])
json.dump(tris, open(a[1], "w")); print("TRIS_OK", len(tris))
