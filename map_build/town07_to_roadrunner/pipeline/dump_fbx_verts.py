import bpy, sys, json
args = sys.argv[sys.argv.index('--') + 1:]
src, out = args[0], args[1]
filt = json.loads(args[2]) if len(args) > 2 else None  # list of [x0,x1,y0,y1] boxes (world) to keep
bpy.ops.wm.read_factory_settings(use_empty=True)
bpy.ops.import_scene.fbx(filepath=src)
res = {"objects": []}
for ob in bpy.data.objects:
    if ob.type != 'MESH': continue
    mw = ob.matrix_world; vs = [mw @ v.co for v in ob.data.vertices]
    if not vs: continue
    xs = [v.x for v in vs]; ys = [v.y for v in vs]; zs = [v.z for v in vs]
    ent = {"name": ob.name, "n": len(vs), "min": [min(xs), min(ys), min(zs)], "max": [max(xs), max(ys), max(zs)],
           "mats": [m.name for m in ob.data.materials if m]}
    if filt:
        keep = [[v.x, v.y, v.z] for v in vs if any(b[0] <= v.x <= b[1] and b[2] <= v.y <= b[3] for b in filt)]
        if keep: ent["verts"] = keep
    res["objects"].append(ent)
json.dump(res, open(out, "w"))
print("DUMP_OK", len(res["objects"]))
