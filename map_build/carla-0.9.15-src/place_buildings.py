"""
Instance EVERY building/prop mesh that CARLA's RoadRunner import left unplaced.

CARLA imports all non-road meshes (buildings, props) as StaticMesh assets but
only instances some of them into the level. This script loads the level, finds
every StaticMesh asset in the map package that is NOT already placed as an actor
(the road/terrain meshes are already placed by import, so they're skipped), and
instances the rest at world origin. RoadRunner exports world coordinates, so
origin + identity = the exact spot you placed them.

Generic: works for ANY map. The map name comes from the CARLA_MAP_NAME env var
(set by update_map.bat) and defaults to Map_v1.

Run (headless, via update_map.bat or manually):
  set CARLA_MAP_NAME=<MapName>
  UE4Editor <uproject> -run=pythonscript -script=place_buildings.py -unattended -nosplash -nopause
Or inside the Editor GUI: File > Execute Python Script (uses default map name).
"""
import os
import unreal

MAP_NAME = os.environ.get("CARLA_MAP_NAME", "Map_v1")
LEVEL = "/Game/{m}/Maps/{m}/{m}".format(m=MAP_NAME)
ROOT = "/Game/" + MAP_NAME


def log(s):
    unreal.log("[place_buildings] " + s)
    print("[place_buildings] " + s)


log("map = %s" % MAP_NAME)

# Ensure the level is loaded (commandlet mode opens no level by default)
try:
    w = unreal.EditorLevelLibrary.get_editor_world()
    cur = w.get_name() if w else ""
except Exception:
    cur = ""
if MAP_NAME not in cur:
    log("loading level %s ..." % LEVEL)
    unreal.EditorLevelLibrary.load_level(LEVEL)
else:
    log("level already open: %s" % cur)

# 1. every StaticMesh asset in the map package
all_assets = unreal.EditorAssetLibrary.list_assets(ROOT, recursive=True, include_folder=False)
mesh_assets = {}
for ap in all_assets:
    name = ap.split("/")[-1].split(".")[0]
    obj = unreal.EditorAssetLibrary.load_asset(ap)
    if isinstance(obj, unreal.StaticMesh):
        mesh_assets[name] = obj
log("static-mesh assets in package: %d" % len(mesh_assets))

# 2. meshes already instanced in the level (road/terrain + any buildings CARLA placed)
placed = set()
for a in unreal.EditorLevelLibrary.get_all_level_actors():
    comp = a.get_component_by_class(unreal.StaticMeshComponent)
    if comp is not None:
        sm = comp.static_mesh
        if sm is not None:
            placed.add(sm.get_name())
log("meshes already in level (skip): %d" % len(placed))

# 3. instance every un-placed mesh at world origin
added = 0
for name, mesh in sorted(mesh_assets.items()):
    if name in placed:
        continue
    actor = unreal.EditorLevelLibrary.spawn_actor_from_object(
        mesh, unreal.Vector(0.0, 0.0, 0.0), unreal.Rotator(0.0, 0.0, 0.0))
    if actor is None:
        log("  ! failed to spawn %s" % name)
        continue
    actor.set_actor_label(name)
    try:
        actor.set_editor_property("Tags", ["Building"])
    except Exception:
        pass
    added += 1

log("newly instanced: %d" % added)
saved = unreal.EditorLevelLibrary.save_current_level()
log("save_current_level -> %s" % saved)
log("DONE")
