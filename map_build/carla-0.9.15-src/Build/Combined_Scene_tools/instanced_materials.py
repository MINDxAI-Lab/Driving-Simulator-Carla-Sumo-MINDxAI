import unreal as u
from pathlib import Path
import json,re
folder=Path(__file__).parent
root='/Game/Combined_Scene'
E=u.EditorAssetLibrary
used={}
for p in E.list_assets(root,recursive=True,include_folder=False):
    if 'rrproto' not in p.lower() or str(E.find_asset_data(p).asset_class)!='StaticMesh':continue
    sm=E.load_asset(p)
    for slot in sm.get_editor_property('static_materials'):
        mat=slot.material_interface
        if mat:
            m=mat.get_base_material() if hasattr(mat,"get_base_material") else mat
            if m.get_path_name().startswith(root+'/'):used[m.get_path_name()]=m
missing=[]
for path,m in used.items():
    if not m.get_editor_property('used_with_instanced_static_meshes'):
        missing.append(path)
        m.set_editor_property('used_with_instanced_static_meshes',True)
        assert E.save_loaded_asset(m,False),path
assert used
(folder/'instanced_materials_checked.json').write_text(json.dumps({'materials':len(used),'updated':len(missing),'updates':missing}))
u.log('RR_MATERIAL_FLAGS '+str((len(used),len(missing))))


