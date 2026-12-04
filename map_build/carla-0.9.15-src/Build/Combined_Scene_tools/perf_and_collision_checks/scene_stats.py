"""Editor commandlet: rendering-cost inventory of a CARLA map level.
Writes JSON to SCENE_STATS_OUT. Env: SCENE_MAP (package name)."""
import json, os, collections
import unreal as u

MAP = os.environ.get("SCENE_MAP", "Combined_Scene")
OUT = os.environ["SCENE_STATS_OUT"]
level = "/Game/{0}/Maps/{0}/{0}".format(MAP)
E = u.EditorLevelLibrary
ESML = u.EditorStaticMeshLibrary
assert E.load_level(level)

tri_cache = {}


def tris(sm):
    k = sm.get_path_name()
    if k in tri_cache:
        return tri_cache[k]
    n = 0
    for si in range(sm.get_num_sections(0)):
        r = u.ProceduralMeshLibrary.get_section_from_static_mesh(sm, 0, si)
        n += len(r[1]) // 3
    info = {"tris": n, "lods": sm.get_num_lods(), "verts": ESML.get_number_verts(sm, 0)}
    bb = sm.get_bounding_box()
    info["size_m"] = [round((bb.max.x - bb.min.x) / 100, 1), round((bb.max.y - bb.min.y) / 100, 1), round((bb.max.z - bb.min.z) / 100, 1)]
    mats = []
    for slot in sm.get_editor_property("static_materials"):
        m = slot.material_interface
        if m is None:
            mats.append("None")
            continue
        base = m.get_base_material() if hasattr(m, "get_base_material") else m
        try:
            bm = str(base.get_editor_property("blend_mode")).split(".")[-1]
        except Exception:
            bm = "?"
        mats.append("%s|%s" % (m.get_name(), bm))
    info["mats"] = mats
    try:
        bs = ESML.get_lod_build_settings(sm, 0)
        info["df_scale"] = bs.get_editor_property("distance_field_resolution_scale")
    except Exception:
        info["df_scale"] = None
    tri_cache[k] = info
    return info


rows = []
lights = collections.Counter()
classes = collections.Counter()
for a in E.get_all_level_actors():
    classes[a.get_class().get_name()] += 1
    for lc in a.get_components_by_class(u.LightComponent):
        lights["%s mob=%s shadow=%s" % (lc.get_class().get_name(), str(lc.mobility).split(".")[-1], lc.cast_shadows)] += 1
    for c in a.get_components_by_class(u.StaticMeshComponent):
        sm = c.static_mesh
        if sm is None:
            continue
        info = tris(sm)
        is_inst = isinstance(c, u.InstancedStaticMeshComponent)
        n = c.get_instance_count() if is_inst else 1
        row = {"actor": a.get_actor_label(), "mesh": sm.get_name(), "inst": n,
               "tris": info["tris"], "total_tris": info["tris"] * n, "lods": info["lods"],
               "size_m": info["size_m"], "mats": info["mats"], "df_scale": info["df_scale"],
               "shadow": c.cast_shadow, "visible": c.is_visible(),
               "hidden_in_game": c.get_editor_property("hidden_in_game"),
               "ld_max_draw": c.get_editor_property("ld_max_draw_distance"),
               "comp": c.get_class().get_name()}
        if is_inst:
            row["cull"] = [c.get_editor_property("instance_start_cull_distance"), c.get_editor_property("instance_end_cull_distance")]
        rows.append(row)

rows.sort(key=lambda r: -r["total_tris"])
summary = {
    "map": MAP,
    "components": len(rows),
    "total_tris": sum(r["total_tris"] for r in rows),
    "instanced_tris": sum(r["total_tris"] for r in rows if r["comp"] != "StaticMeshComponent"),
    "shadow_tris": sum(r["total_tris"] for r in rows if r["shadow"]),
    "instances": sum(r["inst"] for r in rows),
    "lights": dict(lights),
    "classes": dict(classes.most_common(25)),
}
json.dump({"summary": summary, "rows": rows}, open(OUT, "w"), indent=1)
u.log("SCENE_STATS_DONE " + json.dumps(summary))
