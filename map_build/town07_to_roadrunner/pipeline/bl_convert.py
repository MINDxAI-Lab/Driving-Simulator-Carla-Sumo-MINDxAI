"""Blender (headless) stage: UE4 FBX -> RoadRunner-ready FBX with textured materials.

Usage: blender -b --factory-startup --python bl_convert.py -- jobs.json results.json
jobs.json: {"assets": [{"key", "fbx_in", "fbx_out", "slots": {fbx_material_name: spec}, "planar_uv": float|null,
            "flat": bool}], "tex_dir": abs path of PNG textures}
spec: {"texture": png path or null, "alpha": bool, "two_sided": bool, "color": [r,g,b]}
The script records the axis-aligned bounding box of every result in the output FBX frame (meters, Z up).
"""
import bpy, bmesh, sys, json, os, math, traceback

args = sys.argv[sys.argv.index('--') + 1:]
jobs = json.load(open(args[0]))
results = {}


def reset():
    bpy.ops.wm.read_factory_settings(use_empty=True)


_tri_cache = {}


def load_cut_grid(path, cell=2.0):
    if path in _tri_cache:
        return _tri_cache[path]
    tris = json.load(open(path)); grid = {}
    for t in tris:
        xs = [q[0] for q in t]; ys = [q[1] for q in t]
        for i in range(int(math.floor(min(xs) / cell)), int(math.floor(max(xs) / cell)) + 1):
            for j in range(int(math.floor(min(ys) / cell)), int(math.floor(max(ys) / cell)) + 1):
                grid.setdefault((i, j), []).append(t)
    _tri_cache[path] = (grid, cell)
    return grid, cell


def inside_surface(x, y, grid, cell, eps=1e-3):
    for t in grid.get((int(math.floor(x / cell)), int(math.floor(y / cell))), ()):
        (x1, y1), (x2, y2), (x3, y3) = t
        den = (y2 - y3) * (x1 - x3) + (x3 - x2) * (y1 - y3)
        if abs(den) < 1e-12:
            continue
        a = ((y2 - y3) * (x - x3) + (x3 - x2) * (y - y3)) / den
        b = ((y3 - y1) * (x - x3) + (x1 - x3) * (y - y3)) / den
        if a >= -eps and b >= -eps and 1 - a - b >= -eps:
            return True
    return False


def build_material(name, spec, img_cache):
    mat = bpy.data.materials.new(name)
    mat.use_nodes = True
    nt = mat.node_tree
    bsdf = next(n for n in nt.nodes if n.type == 'BSDF_PRINCIPLED')
    bsdf.inputs['Roughness'].default_value = 0.8
    tex = spec.get("texture")
    if tex and os.path.exists(tex):
        img = img_cache.get(tex)
        if img is None:
            img = bpy.data.images.load(tex, check_existing=True)
            img_cache[tex] = img
        node = nt.nodes.new('ShaderNodeTexImage')
        node.image = img
        nt.links.new(node.outputs['Color'], bsdf.inputs['Base Color'])
        if spec.get("alpha"):
            nt.links.new(node.outputs['Alpha'], bsdf.inputs['Alpha'])
            try:
                mat.blend_method = 'CLIP'
            except Exception:
                pass
    else:
        c = spec.get("color") or [0.5, 0.5, 0.5]
        bsdf.inputs['Base Color'].default_value = (c[0], c[1], c[2], 1.0)
    mat.use_backface_culling = not spec.get("two_sided", False)
    return mat


for job in jobs["assets"]:
    key = job["key"]
    try:
        reset()
        bpy.ops.import_scene.fbx(filepath=job["fbx_in"])
        meshes = [o for o in bpy.data.objects if o.type == 'MESH']
        if not meshes:
            results[key] = {"error": "no mesh"}
            continue
        # drop non-mesh helper objects, apply transforms, join
        for o in list(bpy.data.objects):
            if o.type != 'MESH':
                bpy.data.objects.remove(o, do_unlink=True)
        bpy.ops.object.select_all(action='DESELECT')
        for o in meshes:
            o.select_set(True)
        bpy.context.view_layer.objects.active = meshes[0]
        bpy.ops.object.transform_apply(location=True, rotation=True, scale=True)
        if len(meshes) > 1:
            bpy.ops.object.join()
        ob = bpy.context.view_layer.objects.active
        ob.name = key
        me = ob.data
        # materials
        img_cache = {}
        slot_map = job["slots"]
        for i, slot in enumerate(ob.material_slots):
            old = slot.material
            base_name = old.name.split('.')[0] if old else ""
            spec = slot_map.get(base_name) or slot_map.get(old.name if old else "")
            if not spec and (job.get("slot_any") or job.get("planar_uv")) and slot_map:
                spec = next(iter(slot_map.values()))
            spec = spec or {}
            slot.material = build_material(key + "_" + (base_name or "mat%d" % i), spec, img_cache)
        # remove faces that lie completely inside RoadRunner's own ground surface (avoids coplanar flicker)
        cut = job.get("cut")
        if cut:
            grid, cell = load_cut_grid(cut["tris"])
            A = cut["matrix"]
            def to_scene(co):
                return (A[0][0]*co.x + A[0][1]*co.y + A[0][2]*co.z + A[0][3], A[1][0]*co.x + A[1][1]*co.y + A[1][2]*co.z + A[1][3])
            bm = bmesh.new(); bm.from_mesh(me)
            inside = {v.index: inside_surface(*to_scene(v.co), grid, cell) for v in bm.verts}
            kill = [f for f in bm.faces if all(inside[v.index] for v in f.verts)]
            job["_cut_removed"] = len(kill); job["_cut_total"] = len(bm.faces)
            if kill:
                bmesh.ops.delete(bm, geom=kill, context='FACES')
            bm.to_mesh(me); bm.free()
            if len(me.polygons) == 0:
                results[key] = {"empty": True, "cut_removed": job["_cut_removed"]}
                continue
        # keep only the first UV channel (UE exports a lightmap UV as channel 2)
        while len(me.uv_layers) > 1:
            me.uv_layers.remove(me.uv_layers[-1])
        if me.uv_layers:
            me.uv_layers.active_index = 0
        # optional decimation for very large meshes (landscape)
        max_tris = job.get("max_tris")
        ntri = sum(len(p.vertices) - 2 for p in me.polygons)
        if max_tris and ntri > max_tris:
            mod = ob.modifiers.new('dec', 'DECIMATE')
            mod.ratio = max_tris / float(ntri)
            bpy.ops.object.modifier_apply(modifier=mod.name)
            me = ob.data
        # planar UVs for terrain-like meshes (world XY / tile size)
        tile = job.get("planar_uv")
        if tile:
            if not me.uv_layers:
                me.uv_layers.new(name="UVMap")
            uv = me.uv_layers.active.data
            for poly in me.polygons:
                for li in poly.loop_indices:
                    co = me.vertices[me.loops[li].vertex_index].co
                    uv[li].uv = (co.x / tile, co.y / tile)
        # duplicate two-sided faces with flipped winding so they render from both sides
        two_idx = [i for i, s in enumerate(ob.material_slots) if not s.material.use_backface_culling]
        if two_idx:
            bm = bmesh.new()
            bm.from_mesh(me)
            src = [f for f in bm.faces if f.material_index in two_idx]
            if src:
                ret = bmesh.ops.duplicate(bm, geom=src)
                dup = [g for g in ret["geom"] if isinstance(g, bmesh.types.BMFace)]
                bmesh.ops.reverse_faces(bm, faces=dup, flip_multires=False)
            bm.to_mesh(me)
            bm.free()
        # bounding box in export frame (meters)
        xs = [v.co.x for v in me.vertices]; ys = [v.co.y for v in me.vertices]; zs = [v.co.z for v in me.vertices]
        bb = [[min(xs), min(ys), min(zs)], [max(xs), max(ys), max(zs)]]
        os.makedirs(os.path.dirname(job["fbx_out"]), exist_ok=True)
        bpy.ops.object.select_all(action='DESELECT')
        ob.select_set(True)
        bpy.ops.export_scene.fbx(filepath=job["fbx_out"], use_selection=True, object_types={'MESH'},
                                 axis_forward='Y', axis_up='Z', apply_unit_scale=True, bake_space_transform=True,
                                 path_mode='RELATIVE', embed_textures=False, mesh_smooth_type='OFF',
                                 use_mesh_modifiers=False, add_leaf_bones=False)
        results[key] = {"bbox": bb, "tris": sum(len(p.vertices) - 2 for p in me.polygons),
                        "cut_removed": job.get("_cut_removed"), "cut_total": job.get("_cut_total"),
                        "materials": [s.material.name for s in ob.material_slots]}
    except Exception as e:
        results[key] = {"error": "%s\n%s" % (e, traceback.format_exc())}
json.dump(results, open(args[1], "w"), indent=1)
print("BLCONVERT_DONE", len(results), "errors", sum(1 for r in results.values() if "error" in r))
