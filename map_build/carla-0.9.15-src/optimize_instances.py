"""Step [2d/4] of update_map.bat: rendering budget for instanced props (HISM).

Problem (Combined_Scene, 2026-12): the map places 82k props through
HierarchicalInstancedStaticMeshComponents (RRInstances_<prototype> actors, see
Build/Combined_Scene_tools/finish_map.py). The RoadRunner meshes have a single
LOD, no cull distance and all cast dynamic shadows: 188.6 M triangles in total
(Highway_v2: 4.5 M). The server ran at 29-100 fps with only the spectator view
and GPU at 100%, so the 4-camera experiment client got far fewer frames.

Fix, per HISM component (maps without RRInstances_ actors are untouched):
  * meshes with >= LOD_MIN_TRIS triangles and one LOD get generated LODs
    (UE quadric reduction, fixed screen sizes);
  * instances are culled beyond a distance that grows with their size;
  * small instances do not cast dynamic shadows and do not enter the
    distance-field lighting scene.
Idempotent: meshes that already have LODs keep them.

Env: CARLA_MAP_NAME (required), CARLA_OPT_DRYRUN=1 (report only).
"""
import os
import statistics
import unreal as u

MAP = os.environ.get("CARLA_MAP_NAME", "")
DRYRUN = os.environ.get("CARLA_OPT_DRYRUN", "") == "1"
LEVEL = "/Game/{0}/Maps/{0}/{0}".format(MAP)
LOD_MIN_TRIS = 1000
# (fraction of LOD0 triangles, screen size at which the LOD starts)
LOD_CHAIN = [(1.0, 1.0), (0.5, 0.4), (0.2, 0.15), (0.06, 0.05)]
# (largest world dimension below which the rule applies [m], end cull distance [m])
CULL_RULES = [(1.5, 120.0), (4.0, 250.0), (30.0, 800.0)]   # larger: never culled
NO_SHADOW_BELOW_M = 2.0
NO_DF_BELOW_M = 4.0

E = u.EditorLevelLibrary
EAL = u.EditorAssetLibrary
ESML = u.EditorStaticMeshLibrary


def log(s):
    u.log("[optimize_instances] " + s)
    print("[optimize_instances] " + s)


def tri_count(sm):
    n = 0
    for si in range(sm.get_num_sections(0)):
        n += len(u.ProceduralMeshLibrary.get_section_from_static_mesh(sm, 0, si)[1]) // 3
    return n


def world_size_m(sm, comp):
    bb = sm.get_bounding_box()
    ext = (bb.max.x - bb.min.x, bb.max.y - bb.min.y, bb.max.z - bb.min.z)
    n = comp.get_instance_count()
    step = max(1, n // 50)
    dims = []
    for i in range(0, n, step):
        s = comp.get_instance_transform(i, True).scale3d
        dims.append(max(abs(s.x) * ext[0], abs(s.y) * ext[1], abs(s.z) * ext[2]) / 100.0)
    return statistics.median(dims) if dims else 0.0


def make_lods(sm):
    opts = u.EditorScriptingMeshReductionOptions()
    opts.set_editor_property("auto_compute_lod_screen_size", False)
    chain = []
    for pct, ss in LOD_CHAIN:
        r = u.EditorScriptingMeshReductionSettings()
        r.set_editor_property("percent_triangles", pct)
        r.set_editor_property("screen_size", ss)
        chain.append(r)
    opts.set_editor_property("reduction_settings", chain)
    return ESML.set_lods(sm, opts)


if not MAP:
    raise SystemExit("[optimize_instances] CARLA_MAP_NAME is not set")
assert E.load_level(LEVEL), LEVEL

hisms = []
for a in E.get_all_level_actors():
    if a.get_actor_label().startswith("RRInstances_"):
        for c in a.get_components_by_class(u.HierarchicalInstancedStaticMeshComponent):
            if c.static_mesh is not None:
                hisms.append(c)
if not hisms:
    log("no RRInstances_ HISM actors in %s, nothing to do" % MAP)
    raise SystemExit(0)

before = after = 0
lods_made, meshes_saved = 0, {}
n_cull = n_noshadow = 0
for c in hisms:
    sm = c.static_mesh
    tris = tri_count(sm)
    n = c.get_instance_count()
    dim = world_size_m(sm, c)
    before += tris * n
    if tris >= LOD_MIN_TRIS and sm.get_num_lods() == 1 and sm.get_path_name() not in meshes_saved:
        if not DRYRUN:
            k = make_lods(sm)
            if k is None or k < 2:
                log("LOD generation failed for %s (%s)" % (sm.get_name(), k))
            else:
                lods_made += 1
                meshes_saved[sm.get_path_name()] = sm
        else:
            lods_made += 1
    end_cull = 0.0
    for limit, dist in CULL_RULES:
        if dim < limit:
            end_cull = dist
            break
    if not DRYRUN:
        c.set_editor_property("instance_start_cull_distance", int(end_cull * 100))
        c.set_editor_property("instance_end_cull_distance", int(end_cull * 100))
        if dim < NO_SHADOW_BELOW_M:
            c.set_editor_property("cast_shadow", False)
        if dim < NO_DF_BELOW_M:
            c.set_editor_property("affect_distance_field_lighting", False)
        c.modify()
    n_cull += 1 if end_cull > 0 else 0
    n_noshadow += n if dim < NO_SHADOW_BELOW_M else 0
    if tris * n > 2_000_000:
        log("%-55s %6d x %6d tris, %.1f m, cull %s m" % (sm.get_name()[:55], n, tris, dim, int(end_cull) or "-"))

if not DRYRUN:
    for sm in meshes_saved.values():
        EAL.save_loaded_asset(sm, False)
    assert E.save_current_level()
log("%s: %d HISM components, %.1f M triangles at LOD0, LODs generated for %d meshes, "
    "%d components culled by distance, %d instances without shadows"
    % ("DRY RUN" if DRYRUN else "done", len(hisms), before / 1e6, lods_made, n_cull, n_noshadow))
