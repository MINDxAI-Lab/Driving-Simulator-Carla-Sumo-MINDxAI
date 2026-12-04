import json, os, re
from pathlib import Path
import unreal as u

folder=Path(__file__).resolve().parent
src=folder.parents[1]
pkg='Combined_Scene'
level='/Game/{0}/Maps/{0}/{0}'.format(pkg)
E=u.EditorLevelLibrary
assets=u.EditorAssetLibrary
os.environ['CARLA_MAP_NAME']=pkg
os.environ['CARLA_SRC']=str(src)

def run_project_script(name):
    file=src/name
    exec(compile(file.read_bytes(),str(file),'exec'),{'__name__':'__main__','__file__':str(file)})

assert E.load_level(level)
run_project_script('place_buildings.py')
groups=json.loads((folder/'instances.json').read_text())
meshes={}
for p in assets.list_assets('/Game/'+pkg,recursive=True,include_folder=False):
    m=re.search(r'(RRProto\d{4})',p.rsplit('/',1)[-1],re.I)
    if m and str(assets.find_asset_data(p).asset_class)=='StaticMesh':
        key='RRProto'+m.group(1)[-4:]
        if key in meshes: raise RuntimeError('Duplicate prototype '+key)
        meshes[key]=assets.load_asset(p)
if set(meshes)!=set(groups):
    raise RuntimeError("Imported %d of %d mesh templates. Missing %s"%(len(meshes),len(groups),sorted(set(groups)-set(meshes))[:20]))
def counts():
    result={}
    for actor in E.get_all_level_actors():
        label=actor.get_actor_label()
        if label.startswith('RRInstances_'):
            comps=actor.get_components_by_class(u.HierarchicalInstancedStaticMeshComponent)
            assert len(comps)==1,label
            result[label[len('RRInstances_'):]]=comps[0].get_instance_count()
    return result

# Replace each workflow-placed identity template with the corresponding source placements.
for a in E.get_all_level_actors():
    if a.get_actor_label().startswith('RRInstances_'):
        E.destroy_actor(a)
        continue
    if isinstance(a,u.StaticMeshActor):
        sm=a.static_mesh_component.static_mesh
        if sm and re.search(r'RRProto\d{4}',sm.get_name(),re.I):
            E.destroy_actor(a)
for key,rows in groups.items():
    mesh=meshes[key]
    a=E.spawn_actor_from_class(u.ProceduralBuilding,[0,0,0])
    a.set_actor_label('RRInstances_'+key)
    a.set_actor_tick_enabled(False)
    c=u.HierarchicalInstancedStaticMeshComponent(outer=a,name='Instances')
    c.set_static_mesh(mesh)
    c.set_mobility(u.ComponentMobility.STATIC)
    c.set_collision_profile_name('BlockAll')
    c.attach_to_component(a.root_component,'None',u.AttachmentRule.KEEP_RELATIVE,u.AttachmentRule.KEEP_RELATIVE,u.AttachmentRule.KEEP_RELATIVE,False)
    a.set_editor_property('hism_comps',{mesh.get_name():c})
    transforms=[]
    for row in rows:
        t=u.Transform(location=row[:3],scale=row[7:])
        t.rotation=u.Quat(*row[3:7])
        transforms.append(t)
    c.add_instances(transforms,False)
    assert c.get_instance_count()==len(rows),key
assert E.save_current_level()
assert E.load_level(level)
expected={key:len(v) for key,v in groups.items()}
assert counts()==expected,'Instance counts changed on reload'
u.log('RR_INSTANCE_CHECK %d groups %d placements'%(len(expected),sum(expected.values())))
run_project_script('fix_rr_materials.py')
run_project_script('fix_terrain_collision.py')
assert E.load_level(level)
remaining=counts()
for key in set(expected)-set(remaining):
    sm=meshes[key]
    mats=[slot.material_interface for slot in sm.get_editor_property('static_materials')]
    assert any(mat and mat.get_name().lower().startswith('baddefault') for mat in mats),key
assert all(expected[k]==v for k,v in remaining.items())
(folder/'placement_verified.json').write_text(json.dumps({'groups':len(remaining),'instances':sum(remaining.values()),'source_groups':len(expected),'source_instances':sum(expected.values()),'removed_placeholders':sorted(set(expected)-set(remaining))},indent=2))
u.log('RR_FINISH_VERIFIED')

