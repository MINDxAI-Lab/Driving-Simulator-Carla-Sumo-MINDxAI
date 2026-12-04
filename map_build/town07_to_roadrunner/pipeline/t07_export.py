"""Export Town07 environment assets (meshes, textures, placements) from the CARLA UE4 editor.
Read-only on project assets: nothing is saved back into the CARLA content."""
import os, json, math, hashlib
import unreal

OUT = os.environ["T07_EXPORT_DIR"]
ONLY = [s for s in os.environ.get("T07_ONLY", "").split(",") if s]
LEVEL = "/Game/Carla/Maps/Town07"
FBX_DIR = os.path.join(OUT, "fbx")
TEX_DIR = os.path.join(OUT, "tex")
for d in (FBX_DIR, TEX_DIR):
    os.makedirs(d, exist_ok=True)


def log(s):
    unreal.log("[t07exp] " + s)


EXCL_PATH = ("/Game/Carla/Static/Road/", "/Game/Carla/Static/RoadLine/", "/Game/Carla/Static/SideWalk/",
             "/Engine/", "/Game/Carla/Static/Sky/")
# signals already created by RoadRunner from the OpenDRIVE file
EXCL_CLASS = {"BP_Stop_C", "BP_Yield_C", "AmericanLightsTown04_1_C", "AmericanLightsTCross_C",
              "BP_TrafficLightGroup_C", "BP_Sky_C"}
FOLIAGE_KEEP = ("SM_TreePine", "SM_Rushes", "SM_Hedge")

unreal.EditorLevelLibrary.load_level(LEVEL)
world = unreal.EditorLevelLibrary.get_editor_world()
actors = unreal.GameplayStatics.get_all_actors_of_class(world, unreal.Actor)


def tf_dict(t):
    q = t.rotation
    return {"loc": [t.translation.x, t.translation.y, t.translation.z], "quat": [q.x, q.y, q.z, q.w],
            "scale": [t.scale3d.x, t.scale3d.y, t.scale3d.z]}


assets = {}
placements = []
landscapes = []
skipped = {}
validation = []
roadpts = []


def skip(reason, p, n=1):
    skipped.setdefault(reason, {})
    skipped[reason][p] = skipped[reason].get(p, 0) + n


for a in actors:
    cname = a.get_class().get_name()
    if cname in ("VehicleSpawnPoint", "RoutePlanner"):
        l = a.get_actor_location()
        roadpts.append([l.x, l.y, l.z])
        continue
    if isinstance(a, unreal.LandscapeProxy):
        landscapes.append(a)
        continue
    comps = a.get_components_by_class(unreal.StaticMeshComponent)
    if not comps:
        continue
    is_fol = isinstance(a, unreal.InstancedFoliageActor)
    for c in comps:
        sm = c.get_editor_property("static_mesh")
        if sm is None:
            continue
        p = sm.get_path_name()
        is_ism = isinstance(c, unreal.InstancedStaticMeshComponent)
        n_inst = c.get_instance_count() if is_ism else 1
        if cname in EXCL_CLASS:
            skip("class " + cname, p, n_inst)
            continue
        if p.startswith(EXCL_PATH):
            skip("path", p, n_inst)
            continue
        if is_fol and not any(k in p for k in FOLIAGE_KEEP):
            skip("foliage groundcover", p, n_inst)
            continue
        if ONLY and not any(k in p for k in ONLY):
            continue
        try:
            vis = bool(c.get_editor_property("visible")) and not bool(c.get_editor_property("hidden_in_game"))
        except Exception:
            vis = True
        if not vis or a.is_hidden_ed():
            skip("hidden", p, n_inst)
            continue
        cc = c.get_class().get_name()
        if cc == "SplineMeshComponent":
            skip("splinemesh (deformed, placed rigid)", p, 1)
        mats = [m.get_path_name() if m else "" for m in c.get_materials()]
        defaults = [s.get_editor_property("material_interface") for s in sm.get_editor_property("static_materials")]
        defaults = [m.get_path_name() if m else "" for m in defaults]
        base = sm.get_name()
        key = base if mats == defaults else base + "__" + hashlib.md5("|".join(mats).encode()).hexdigest()[:6]
        if key not in assets:
            cat = p.split("/Static/")[-1].split("/")[0] if "/Static/" in p else "Other"
            assets[key] = {"mesh": p, "mats": mats, "slot_default": defaults, "category": cat}
        if is_ism:
            for i in range(n_inst):
                t = c.get_instance_transform(i, True)
                if isinstance(t, tuple):
                    t = t[-1]
                if t is None:
                    continue
                d = tf_dict(t)
                d.update({"key": key, "actor": a.get_actor_label(), "cls": cname, "comp": cc})
                placements.append(d)
        else:
            d = tf_dict(c.get_world_transform())
            d.update({"key": key, "actor": a.get_actor_label(), "cls": cname, "comp": cc})
            placements.append(d)
            if cname == "StaticMeshActor" and len(validation) < 80:
                o, e = a.get_actor_bounds(False)
                validation.append({"key": key, "idx": len(placements) - 1,
                                   "aabb_origin": [o.x, o.y, o.z], "aabb_extent": [e.x, e.y, e.z]})
log("assets %d placements %d landscapes %d" % (len(assets), len(placements), len(landscapes)))


def export_task(obj, filename, exporter, options=None, selected=False):
    t = unreal.AssetExportTask()
    t.set_editor_property("object", obj)
    t.set_editor_property("filename", filename)
    t.set_editor_property("exporter", exporter)
    t.set_editor_property("automated", True)
    t.set_editor_property("prompt", False)
    t.set_editor_property("replace_identical", True)
    t.set_editor_property("selected", selected)
    if options is not None:
        t.set_editor_property("options", options)
    ok = unreal.Exporter.run_asset_export_task(t)
    return bool(ok) and os.path.exists(filename)


fbx_opt = unreal.FbxExportOption()
for k, v in (("level_of_detail", False), ("collision", False), ("vertex_color", True)):
    fbx_opt.set_editor_property(k, v)

exported_mesh = {}
for key, info in assets.items():
    mp = info["mesh"]
    sm = unreal.EditorAssetLibrary.load_asset(mp)
    bb = sm.get_bounding_box()
    info["ue_bbox"] = [[bb.min.x, bb.min.y, bb.min.z], [bb.max.x, bb.max.y, bb.max.z]]
    if mp in exported_mesh:
        info["fbx"] = exported_mesh[mp]
        continue
    fn = os.path.join(FBX_DIR, sm.get_name() + ".fbx")
    ok = export_task(sm, fn, unreal.StaticMeshExporterFBX(), fbx_opt)
    info["fbx"] = fn if ok else None
    exported_mesh[mp] = info["fbx"]
    if not ok:
        log("FBX export FAILED " + mp)

land_out = []
if not ONLY or "Landscape" in ONLY:
    for i, ls in enumerate(landscapes):
        unreal.EditorLevelLibrary.set_selected_level_actors([ls])
        fn = os.path.join(FBX_DIR, "Landscape_%d.fbx" % i)
        ok = export_task(world, fn, unreal.LevelExporterFBX(), fbx_opt, selected=True)
        m = ls.get_editor_property("landscape_material")
        land_out.append({"fbx": fn if ok else None, "material": m.get_path_name() if m else None,
                         "actor_tf": tf_dict(ls.get_actor_transform())})
        log("landscape export %s ok=%s" % (fn, ok))

# ---------------- materials / textures ----------------
ar = unreal.AssetRegistryHelpers.get_asset_registry()
dep_opts = unreal.AssetRegistryDependencyOptions()
for k, v in (("include_soft_package_references", True), ("include_hard_package_references", True),
             ("include_searchable_names", False), ("include_soft_management_references", False),
             ("include_hard_management_references", False)):
    try:
        dep_opts.set_editor_property(k, v)
    except Exception:
        pass
MEL = unreal.MaterialEditingLibrary


def pkg_of(path):
    return path.split(".")[0]


def deps(pkg):
    try:
        return [str(x) for x in (ar.get_dependencies(unreal.Name(pkg), dep_opts) or [])]
    except Exception:
        return []


def assets_in_pkg(pkg):
    try:
        return ar.get_assets_by_package_name(unreal.Name(pkg), False) or []
    except Exception:
        return []


def tex_candidates(mat):
    pkgs = []
    m = mat
    while m is not None:
        pkgs.append(pkg_of(m.get_path_name()))
        m = m.get_editor_property("parent") if isinstance(m, unreal.MaterialInstance) else None
    seen = set()
    cands = {}
    funcs = []
    for p in pkgs:
        for dp in deps(p):
            if dp in seen:
                continue
            seen.add(dp)
            for ad in assets_in_pkg(dp):
                cls = str(ad.asset_class)
                if cls == "Texture2D":
                    cands[str(ad.object_path)] = "direct"
                elif cls == "MaterialFunction":
                    funcs.append(dp)
    for fp in funcs:
        for dp in deps(fp):
            for ad in assets_in_pkg(dp):
                if str(ad.asset_class) == "Texture2D":
                    cands.setdefault(str(ad.object_path), "func")
    params = {}
    try:
        base = mat.get_base_material()
        for n in MEL.get_texture_parameter_names(base):
            if isinstance(mat, unreal.MaterialInstance):
                v = MEL.get_material_instance_texture_parameter_value(mat, n)
            else:
                v = MEL.get_material_default_texture_parameter_value(base, n)
            if v:
                params[v.get_path_name()] = str(n)
                cands.setdefault(v.get_path_name(), "param")
    except Exception:
        pass
    return cands, params


BAD = ("norm", "_n.", "_nrm", "orm", "rough", "spec", "mask", "_ao", "height", "noise", "detail", "emiss",
       "metal", "_m.", "_r.", "_s.", "opac", "disp", "bump", "cavity", "grunge", "dirt", "lut", "cube", "hdr")
GOOD = (("basecolor", 6), ("base_color", 6), ("albedo", 6), ("diffuse", 6), ("diff", 5), ("_d_", 4),
        ("_d.", 4), ("_bc", 4), ("color", 3), ("_col", 2), ("_c.", 2))


def pick_basecolor(mat):
    cands, params = tex_candidates(mat)
    scored = []
    for tp, src in cands.items():
        t = unreal.EditorAssetLibrary.load_asset(tp)
        if not isinstance(t, unreal.Texture2D):
            continue
        n = t.get_name().lower() + "."
        try:
            cs = str(t.get_editor_property("compression_settings"))
            srgb = bool(t.get_editor_property("srgb"))
        except Exception:
            cs, srgb = "", True
        s = 0.0
        if "NORMALMAP" in cs.upper():
            s -= 50
        if not srgb:
            s -= 8
        if any(b in n for b in BAD):
            s -= 6
        for g, w in GOOD:
            if g in n:
                s += w
                break
        if src == "func":
            s -= 2
        pn = params.get(tp, "").lower()
        if pn:
            s += 3
            if any(k in pn for k in ("diffuse", "basecolor", "base color", "albedo", "color", "texture")):
                s += 5
            if any(k in pn for k in ("normal", "rough", "mask", "spec", "orm")):
                s -= 8
        try:
            s += math.log2(max(t.blueprint_get_size_x(), 1)) / 6.0
        except Exception:
            pass
        scored.append((s, tp, pn, srgb, cs))
    scored.sort(key=lambda x: -x[0])
    return scored


def vec_tint(mat):
    out = {}
    try:
        base = mat.get_base_material()
        for n in MEL.get_vector_parameter_names(base):
            if isinstance(mat, unreal.MaterialInstance):
                v = MEL.get_material_instance_vector_parameter_value(mat, n)
            else:
                v = MEL.get_material_default_vector_parameter_value(base, n)
            if v is not None:
                out[str(n)] = [v.r, v.g, v.b, v.a]
    except Exception:
        pass
    return out


tex_cache = {}


def export_tex(tp):
    if tp in tex_cache:
        return tex_cache[tp]
    t = unreal.EditorAssetLibrary.load_asset(tp)
    fn = os.path.join(TEX_DIR, t.get_name() + ".tga")
    ok = export_task(t, fn, unreal.TextureExporterTGA())
    if not ok:
        fn2 = os.path.join(TEX_DIR, t.get_name() + ".bmp")
        ok = export_task(t, fn2, unreal.TextureExporterBMP())
        fn = fn2 if ok else None
    tex_cache[tp] = fn
    return fn


materials = {}
all_mats = set()
for info in assets.values():
    all_mats.update(m for m in info["mats"] + info["slot_default"] if m)
for l in land_out:
    if l["material"]:
        all_mats.add(l["material"])
for mp in sorted(all_mats):
    m = unreal.EditorAssetLibrary.load_asset(mp)
    if m is None:
        continue
    base = m.get_base_material()
    try:
        blend = str(base.get_editor_property("blend_mode"))
        two = bool(base.get_editor_property("two_sided"))
    except Exception:
        blend, two = "?", False
    sc = pick_basecolor(m)
    ent = {"name": m.get_name(), "blend": blend, "two_sided": two, "tints": vec_tint(m),
           "candidates": [[round(s, 2), tp.split(".")[-1], pn] for s, tp, pn, _, _ in sc[:8]], "texture": None}
    for s, tp, pn, srgb, cs in sc:
        if s < -5:
            break
        f = export_tex(tp)
        if f:
            ent["texture"] = f
            ent["texture_asset"] = tp
            break
    materials[mp] = ent

json.dump({"assets": assets, "placements": placements, "landscapes": land_out, "materials": materials,
           "skipped": skipped, "validation": validation, "roadpts": roadpts},
          open(os.path.join(OUT, "t07_export.json"), "w"), indent=1)
log("DONE assets=%d placements=%d materials=%d textures=%d" % (
    len(assets), len(placements), len(materials), len([v for v in tex_cache.values() if v])))
