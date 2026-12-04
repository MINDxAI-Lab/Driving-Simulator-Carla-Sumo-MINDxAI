"""Step [2c/4] of update_map.bat: subdivided collision for map-sized meshes with very long triangles.

Problem (Highway_v2 start ramp, 2026-10): RoadRunner exports the terrain as a few thousand
sliver triangles up to ~800 m long and ~8 m wide. PhysX cooks such triangles inaccurately;
near the ramp the terrain collision rose up to 15 cm above the road although the render mesh
and the RoadRunner FBX are correct, so cars bounced on a road that looks flat.

Fix: the render mesh is kept. A copy whose triangle edges are at most TARGET_EDGE_M is made
with Blender (subdivide_collision_blender.py), imported into /Game/<MAP>/Static/Collision/
and set as the mesh's ComplexCollisionMesh. Verified on Highway_v2: lane points hitting the
terrain on the ramp 94 -> 0.

Env: CARLA_MAP_NAME (required), BLENDER_EXE (optional), CARLA_TC_DRYRUN=1 (report only).
"""
import os, subprocess, tempfile, unreal

MAP = os.environ.get("CARLA_MAP_NAME", "")
SRC = os.environ.get("CARLA_SRC", r"C:\Users\28984\Desktop\Project\carla_ori_code\carla-0.9.15-src")
BLENDER = os.environ.get("BLENDER_EXE", r"C:\Program Files\Blender Foundation\Blender 5.2\blender.exe")
HELPER = os.path.join(SRC, "subdivide_collision_blender.py")
DRYRUN = os.environ.get("CARLA_TC_DRYRUN", "") == "1"
BIG_MESH_CM = 10000.0    # only map-sized meshes (same threshold as fix_rr_materials.py)
LONG_EDGE_CM = 10000.0   # ... that have a triangle edge longer than 100 m
TARGET_EDGE_M = 50.0
ROOT = "/Game/" + MAP
COL_DIR = ROOT + "/Static/Collision"
EAL = unreal.EditorAssetLibrary
ESML = unreal.EditorStaticMeshLibrary


def log(s):
    unreal.log("[fix_terrain_collision] " + s)
    print("[fix_terrain_collision] " + s)


def longest_edge_cm(sm):
    best, n_long = 0.0, 0
    for si in range(sm.get_num_sections(0)):
        r = unreal.ProceduralMeshLibrary.get_section_from_static_mesh(sm, 0, si)
        V = [(v.x, v.y, v.z) for v in r[0]]
        idx = list(r[1])
        for k in range(0, len(idx), 3):
            a, b, c = V[idx[k]], V[idx[k + 1]], V[idx[k + 2]]
            e = max((p[0] - q[0]) ** 2 + (p[1] - q[1]) ** 2 + (p[2] - q[2]) ** 2 for p, q in ((a, b), (b, c), (c, a))) ** 0.5
            if e > LONG_EDGE_CM:
                n_long += 1
            best = max(best, e)
    return best, n_long


def export_fbx(sm, path):
    opt = unreal.FbxExportOption()
    opt.set_editor_property("level_of_detail", False)
    opt.set_editor_property("collision", False)
    t = unreal.AssetExportTask()
    for k, v in (("object", sm), ("filename", path), ("exporter", unreal.StaticMeshExporterFBX()), ("automated", True),
                 ("prompt", False), ("replace_identical", True), ("options", opt)):
        t.set_editor_property(k, v)
    return unreal.Exporter.run_asset_export_task(t)


def import_fbx(path, name):
    task = unreal.AssetImportTask()
    for k, v in (("filename", path), ("destination_path", COL_DIR), ("destination_name", name), ("automated", True),
                 ("save", False), ("replace_existing", True)):
        task.set_editor_property(k, v)
    ui = unreal.FbxImportUI()
    ui.set_editor_property("import_mesh", True)
    ui.set_editor_property("import_as_skeletal", False)
    ui.set_editor_property("import_materials", False)
    ui.set_editor_property("import_textures", False)
    smd = ui.get_editor_property("static_mesh_import_data")
    smd.set_editor_property("combine_meshes", True)
    smd.set_editor_property("auto_generate_collision", False)
    smd.set_editor_property("generate_lightmap_u_vs", False)
    task.set_editor_property("options", ui)
    unreal.AssetToolsHelpers.get_asset_tools().import_asset_tasks([task])
    paths = task.get_editor_property("imported_object_paths")
    return EAL.load_asset(str(paths[0])) if paths else None


if not MAP:
    raise SystemExit("[fix_terrain_collision] CARLA_MAP_NAME is not set")

done, failed = [], []
tmp = tempfile.mkdtemp(prefix="carla_col_")
for ap in EAL.list_assets(ROOT, recursive=True, include_folder=False):
    if ap.startswith(COL_DIR + "/"):
        continue
    if str(EAL.find_asset_data(ap).asset_class) != "StaticMesh":
        continue
    sm = EAL.load_asset(ap)
    bb = sm.get_bounding_box()
    if max(bb.max.x - bb.min.x, bb.max.y - bb.min.y, bb.max.z - bb.min.z) <= BIG_MESH_CM:
        continue
    edge, n_long = longest_edge_cm(sm)
    log("%s: longest triangle edge %.0f m, %d triangles over %.0f m" % (sm.get_name(), edge / 100, n_long, LONG_EDGE_CM / 100))
    if edge <= LONG_EDGE_CM or DRYRUN:
        continue
    name = sm.get_name() + "_Collision"
    src, dst = os.path.join(tmp, sm.get_name() + ".fbx"), os.path.join(tmp, name + ".fbx")
    if not export_fbx(sm, src):
        failed.append(sm.get_name() + " (export)")
        continue
    r = subprocess.run([BLENDER, "-b", "--python", HELPER, "--", src, dst, str(TARGET_EDGE_M)],
                       stdout=subprocess.PIPE, stderr=subprocess.STDOUT, universal_newlines=True, timeout=3600)
    summary = [l for l in r.stdout.splitlines() if l.startswith("SUBDIV_DONE")]
    if not summary or not os.path.isfile(dst):
        failed.append(sm.get_name() + " (blender)")
        log(r.stdout[-2000:])
        continue
    col = import_fbx(dst, name)
    if col is None:
        failed.append(sm.get_name() + " (import)")
        continue
    cb, sb = col.get_bounding_box(), sm.get_bounding_box()
    off = max(abs(cb.min.x - sb.min.x), abs(cb.min.y - sb.min.y), abs(cb.min.z - sb.min.z),
              abs(cb.max.x - sb.max.x), abs(cb.max.y - sb.max.y), abs(cb.max.z - sb.max.z))
    if off > 1.0:  # cm; the copy must cover exactly the same space as the render mesh
        failed.append("%s (bbox off by %.1f cm)" % (sm.get_name(), off))
        continue
    bs = ESML.get_lod_build_settings(col, 0)
    bs.set_editor_property("distance_field_resolution_scale", 0.0)
    bs.set_editor_property("generate_lightmap_u_vs", False)
    ESML.set_lod_build_settings(col, 0, bs)
    try:
        if sm.get_material(0):
            col.set_material(0, sm.get_material(0))  # keep the same physical material
    except Exception as e:
        log("%s: material not copied (%s)" % (name, e))
    sm.set_editor_property("complex_collision_mesh", col)
    EAL.save_loaded_asset(col, False)
    EAL.save_loaded_asset(sm, False)
    done.append("%s (%s)" % (sm.get_name(), summary[0].replace("SUBDIV_DONE ", "")))

log("%s: subdivided collision set on %d meshes: %s" % ("DRY RUN" if DRYRUN else "done", len(done), "; ".join(done)))
if failed:
    log("FAILED: " + "; ".join(failed))
