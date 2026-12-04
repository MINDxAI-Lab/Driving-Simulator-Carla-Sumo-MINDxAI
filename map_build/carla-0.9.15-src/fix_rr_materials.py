"""
Post-import fixes for RoadRunner maps in CARLA (run after place_buildings.py).

1) See-through sign faces / leaves.
   When an FBX material has a TransparentColor texture (RoadRunner signs, tree
   leaves, fences), UE 4.26's FBX importer makes the material BLEND_Translucent and
   wires the texture's RGB output into Opacity. A scalar input keeps only the red
   channel, so dark or green pixels (sign boards, black symbols, leaves) turn
   transparent and the real alpha channel is ignored.
   Fix: switch such materials to BLEND_Masked and drive OpacityMask from the
   texture's alpha (A). Glass / water / window materials stay translucent.
   Leaf / foliage materials are also made two-sided.

2) Black patches on thin single-sided meshes (e.g. a sign that is one quad).
   CARLA's sky light is movable, so sky occlusion comes from distance-field AO.
   The distance field of an open, single-sided plane treats the space behind it as
   solid, and DFAO then blacks out parts of the face. Translucent meshes are not in
   the distance field, so this only shows up once step 1 makes them masked.
   Fix: every static mesh that uses a masked material gets
   "Generate Distance Field As If Two Sided".

   (Turned out not to be the cause of the black sign patch; kept because it is
   UE's recommended setting for thin masked cards.)

2b) Map-sized meshes (terrain, roads, curbs, sidewalks, markings exported as one
   untiled mesh each, kilometres long). UE caps a mesh distance field at about 128
   cells per axis, so a 4 km terrain gets ~30 m cells and the space several metres
   above the ground counts as "inside" -> DFAO turns nearby signs/props pitch black
   with a hard edge where the cell boundary crosses them (Highway_v2 REST AREA sign).
   Fix: meshes whose bounding box exceeds BIG_MESH_CM on any axis get
   distance_field_resolution_scale = 0 (no distance field; they no longer occlude
   in DFAO, everything of normal size keeps its AO).

3) RoadRunner assets that were missing at export time come out with RoadRunner's
   placeholder material (BadDefault*, checkerboard texture). Actors using it are
   removed from the level.

Generic: works for ANY map. Map name from CARLA_MAP_NAME (set by update_map.bat).
Run headless (as update_map.bat does):
  set CARLA_MAP_NAME=<MapName>
  UE4Editor <uproject> -run=pythonscript -script=fix_rr_materials.py -unattended -nosplash -nopause
"""
import os
import re
import unreal

MAP_NAME = os.environ.get("CARLA_MAP_NAME", "Map_v1")
ROOT = "/Game/" + MAP_NAME
LEVEL = "/Game/{m}/Maps/{m}/{m}".format(m=MAP_NAME)
KEEP_TRANSLUCENT = re.compile(r"glass|water|window", re.I)
TWO_SIDED = re.compile(r"leaf|leaves|foliage|bush|grass|fern|ivy", re.I)
PLACEHOLDER = re.compile(r"^BadDefault", re.I)
BIG_MESH_CM = 10000.0  # 100 m
MEL = unreal.MaterialEditingLibrary
ESML = unreal.EditorStaticMeshLibrary


def log(s):
    unreal.log("[fix_rr_materials] " + s)
    print("[fix_rr_materials] " + s)


assets = unreal.EditorAssetLibrary.list_assets(ROOT, recursive=True, include_folder=False)

# ---- 1) translucent (opacity = texture red channel) -> masked (opacity mask = texture alpha)
fixed, kept, skipped = [], [], []
for ap in assets:
    ad = unreal.EditorAssetLibrary.find_asset_data(ap)
    if str(ad.asset_class) != "Material":
        continue
    m = unreal.EditorAssetLibrary.load_asset(ap)
    if m.get_editor_property("blend_mode") != unreal.BlendMode.BLEND_TRANSLUCENT:
        continue
    name = m.get_name()
    if KEEP_TRANSLUCENT.search(name):
        kept.append(name)
        continue
    node = MEL.get_material_property_input_node(m, unreal.MaterialProperty.MP_OPACITY)
    if not isinstance(node, unreal.MaterialExpressionTextureSample):
        skipped.append(name)
        continue
    m.set_editor_property("blend_mode", unreal.BlendMode.BLEND_MASKED)
    if not MEL.connect_material_property(node, "A", unreal.MaterialProperty.MP_OPACITY_MASK):
        m.set_editor_property("blend_mode", unreal.BlendMode.BLEND_TRANSLUCENT)
        skipped.append(name + " (connect failed)")
        continue
    if TWO_SIDED.search(name):
        m.set_editor_property("two_sided", True)
    MEL.recompile_material(m)
    unreal.EditorAssetLibrary.save_loaded_asset(m, False)
    fixed.append(name)
log("map=%s fixed=%d kept_translucent=%d skipped=%d" % (MAP_NAME, len(fixed), len(kept), len(skipped)))
for n in fixed:
    log("  masked: " + n)
for n in kept:
    log("  kept translucent: " + n)
for n in skipped:
    log("  skipped: " + n)

# ---- 2) distance field "as if two sided" for meshes that use a masked material
df_set = 0
placeholder_meshes = set()
for ap in assets:
    ad = unreal.EditorAssetLibrary.find_asset_data(ap)
    if str(ad.asset_class) != "StaticMesh":
        continue
    sm = unreal.EditorAssetLibrary.load_asset(ap)
    mats = [s.get_editor_property("material_interface") for s in sm.get_editor_property("static_materials")]
    mats = [x for x in mats if x is not None]
    if any(PLACEHOLDER.search(x.get_name()) for x in mats):
        placeholder_meshes.add(sm.get_path_name())
    masked = False
    for x in mats:
        base = x.get_base_material() if hasattr(x, "get_base_material") else x
        try:
            if base.get_editor_property("blend_mode") == unreal.BlendMode.BLEND_MASKED:
                masked = True
                break
        except Exception:
            pass
    if not masked:
        continue
    bs = ESML.get_lod_build_settings(sm, 0)
    if bs.get_editor_property("generate_distance_field_as_if_two_sided"):
        continue
    bs.set_editor_property("generate_distance_field_as_if_two_sided", True)
    ESML.set_lod_build_settings(sm, 0, bs)
    unreal.EditorAssetLibrary.save_loaded_asset(sm, False)
    df_set += 1
log("distance field as-if-two-sided set on %d meshes" % df_set)

# ---- 2b) no distance field for map-sized meshes (their ~30 m DF cells black out nearby objects in DFAO)
big = []
for ap in assets:
    ad = unreal.EditorAssetLibrary.find_asset_data(ap)
    if str(ad.asset_class) != "StaticMesh":
        continue
    sm = unreal.EditorAssetLibrary.load_asset(ap)
    bb = sm.get_bounding_box()
    if max(bb.max.x - bb.min.x, bb.max.y - bb.min.y, bb.max.z - bb.min.z) <= BIG_MESH_CM:
        continue
    bs = ESML.get_lod_build_settings(sm, 0)
    if bs.get_editor_property("distance_field_resolution_scale") != 0.0:
        bs.set_editor_property("distance_field_resolution_scale", 0.0)
        ESML.set_lod_build_settings(sm, 0, bs)
        unreal.EditorAssetLibrary.save_loaded_asset(sm, False)
    big.append(sm.get_name())
log("distance field disabled on %d map-sized meshes: %s" % (len(big), ", ".join(big)))

# ---- 3) remove actors that use RoadRunner's missing-asset placeholder material
removed = []
if placeholder_meshes:
    unreal.EditorLevelLibrary.load_level(LEVEL)
    world = unreal.EditorLevelLibrary.get_editor_world()
    for a in unreal.GameplayStatics.get_all_actors_of_class(world, unreal.Actor):
        for c in a.get_components_by_class(unreal.StaticMeshComponent):
            sm = c.get_editor_property("static_mesh")
            used = [x.get_name() for x in c.get_materials() if x is not None]
            if (sm and sm.get_path_name() in placeholder_meshes) or any(PLACEHOLDER.search(n) for n in used):
                removed.append(a.get_actor_label())
                unreal.EditorLevelLibrary.destroy_actor(a)
                break
    if removed:
        unreal.EditorLevelLibrary.save_current_level()
log("removed %d placeholder actors (missing RoadRunner assets): %s" % (len(removed), ", ".join(removed)))
