"""Export only the Town07 landscape to FBX. The level is modified in memory only and never saved."""
import os, json
import unreal

OUT = os.environ["T07_EXPORT_DIR"]
fn = os.path.join(OUT, "fbx", "Landscape_0.fbx")
unreal.EditorLevelLibrary.load_level("/Game/Carla/Maps/Town07")
world = unreal.EditorLevelLibrary.get_editor_world()
lands = [a for a in unreal.GameplayStatics.get_all_actors_of_class(world, unreal.Actor) if isinstance(a, unreal.LandscapeProxy)]


def export(selected):
    opt = unreal.FbxExportOption()
    for k, v in (("level_of_detail", False), ("collision", False)):
        opt.set_editor_property(k, v)
    t = unreal.AssetExportTask()
    for k, v in (("object", world), ("filename", fn), ("exporter", unreal.LevelExporterFBX()), ("automated", True),
                 ("prompt", False), ("replace_identical", True), ("selected", selected), ("options", opt)):
        t.set_editor_property(k, v)
    return bool(unreal.Exporter.run_asset_export_task(t)) and os.path.exists(fn)


unreal.EditorLevelLibrary.select_nothing()
for l in lands:
    unreal.EditorLevelLibrary.set_actor_selection_state(l, True)
ok = export(True)
method = "selection"
if not ok:
    method = "remove-others"
    keep = set(l.get_name() for l in lands)
    for a in unreal.GameplayStatics.get_all_actors_of_class(world, unreal.Actor):
        if a.get_name() in keep or isinstance(a, (unreal.WorldSettings, unreal.Brush)):
            continue
        try:
            unreal.EditorLevelLibrary.destroy_actor(a)
        except Exception:
            pass
    ok = export(False)
unreal.log("[t07land] ok=%s method=%s size=%s" % (ok, method, os.path.getsize(fn) if os.path.exists(fn) else 0))
d = json.load(open(os.path.join(OUT, "t07_export.json")))
if ok and d["landscapes"]:
    d["landscapes"][0]["fbx"] = fn
    json.dump(d, open(os.path.join(OUT, "t07_export.json"), "w"), indent=1)
