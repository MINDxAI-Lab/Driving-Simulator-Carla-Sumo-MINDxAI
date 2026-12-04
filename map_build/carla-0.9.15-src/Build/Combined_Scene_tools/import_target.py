import importlib.util, os, sys
from pathlib import Path
root=Path(__file__).resolve().parents[2]
spec=importlib.util.spec_from_file_location('carla_import', root/'Util/BuildTools/Import.py')
m=importlib.util.module_from_spec(spec)
spec.loader.exec_module(m)
d=str(root/'Import')
pkg='Combined_Scene'
import json
with open(root/'Import/Combined_Scene.json') as f: maps=json.load(f)['maps']
assert len(maps)==1 and maps[0]['name']==pkg
m.copy_roadpainter_config_files(pkg)
m.import_assets(pkg,d,[],maps,False,2000,300)
m.move_assets_commandlet(pkg,maps)
m.prepare_maps_commandlet_for_cooking(pkg,only_prepare_maps=True)
m.load_asset_materials_commandlet(pkg)
m.build_binary_for_tm(pkg,d,maps)
print('TARGET_IMPORT_DONE',flush=True)
