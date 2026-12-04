from fbx_data import *
import numpy as np
from scipy.spatial.transform import Rotation
from functools import lru_cache
from collections import defaultdict
import json, io

outdir=Path(__file__).parent
models={}; geoms={}; mat_ids=set()
for row in sub(top(b'Objects')):
    tag=row[0]
    if tag not in (b'Model',b'Geometry',b'Material'): continue
    i,name,kind=rowvals(row)
    if tag==b'Geometry':
        geoms[i]=objname(name)
    elif tag==b'Material': mat_ids.add(i)
    else: models[i]=(objname(name),row)
parents={}; geom={}; mats=defaultdict(list)
for row in sub(top(b'Connections')):
    a=rowvals(row)
    if a[0]!=b'OO': continue
    i,p=a[1:3]
    if i in models: parents[i]=p
    elif p in models:
        if i in geoms: geom[p]=i
        if i in mat_ids: mats[p].append(i)
groups=defaultdict(list)
for i,g in geom.items(): groups[(g,tuple(mats[i]))].append(i)
print('unique',len(groups),'groups by repeat count',collections.Counter(len(v) for v in groups.values()).most_common(14),flush=True)
print('road types',[(geoms[g],len(v)) for (g,m),v in groups.items() if 'Roads_' in geoms[g]][:90],flush=True)

@lru_cache(None)
def matrix(i):
    if i==0:return np.eye(4)
    x={}
    for row in sub(models[i][1]):
        if row[0]==b'Properties70':
            for q in sub(row):
                a=rowvals(q)
                if a[0].startswith(b'Lcl '): x[a[0]]=a[4:]
    m=np.eye(4)
    if b'Lcl Rotation' in x: m[:3,:3]=Rotation.from_euler('xyz',x[b'Lcl Rotation'],degrees=True).as_matrix()
    m[:3,:3]*=x.get(b'Lcl Scaling',[1.,1.,1.])
    m[:3,3]=x.get(b'Lcl Translation',[0.,0.,0.])
    return matrix(parents[i])@m

keep=set(); prototypes={}; newnames={}; group_data={}; max_shear=0
for (g,mats_key),items in groups.items():
    i=items[0]
    if len(items)==1:
        while i and i not in keep:
            keep.add(i); i=parents[i]
        continue
    key='RRProto%04d'%len(prototypes)
    prototypes[i]=key
    newnames[i]=models[i][0]+'_'+key
    ms=np.stack([matrix(j) for j in items])
    ms[:,1,:]*=-1
    ms[:,:,1]*=-1
    basis=ms[:,:3,:3]
    scales=np.linalg.norm(basis,axis=1)
    if (scales<1e-8).any(): raise ValueError('Singular '+key)
    scales[:,0]*=np.sign(np.linalg.det(basis))
    rots=basis/scales[:,None,:]
    err=np.max(np.abs(np.transpose(rots,(0,2,1))@rots-np.eye(3)))
    max_shear=max(max_shear,err)
    trs=np.concatenate([ms[:,:3,3]*100,Rotation.from_matrix(rots).as_quat(),scales],axis=1)
    group_data[key]=np.round(trs,8).tolist()
if set(prototypes)&keep: raise ValueError('A required parent is a prototype')
keep.update(prototypes)
print('prototypes',len(prototypes),'instances',sum(map(len,group_data.values())),'max shear',max_shear,flush=True)
(outdir/'instances.json').write_text(json.dumps(group_data,separators=(',',':')))
def string(s): return b'S'+struct.pack('<I',len(s))+s
def make_model(i):
    s=newnames[i].encode()+b'\0\1Model'
    return struct.pack('<cq',b'L',i)+string(s)+string(b'Mesh')
def write_fbx(path,selected,proto):
    f=path.open('wb')
    f.write(data[:27])
    def write(row,context=None):
        tag,st,en,p,n=row
        raw=data[p:p+n]; nprops=struct.unpack_from('<Q',data,st+8)[0]
        omit_children=False
        if context==b'Objects' and tag==b'Model':
            i=rowvals(row)[0]
            if i not in selected: return
            if i in proto:
                raw=make_model(i)
        if context==b'Connections':
            a=rowvals(row)
            if a[1] in models and a[1] not in selected: return
            if a[2] in models and a[2] not in selected and not (a[1] in proto and a[0]==b'OO'): return
            if a[1] in proto and a[0]==b'OO':
                raw=string(b'OO')+struct.pack('<cqcq',b'L',a[1],b'L',0)
        here=f.tell(); f.write(bytes(25));f.write(tag);f.write(raw)
        if not omit_children and en>p+n:
            for child in sub(row):
                if tag==b"Model" and context==b"Objects" and rowvals(row)[0] in proto and child[0]==b"Properties70":
                    continue
                write(child,tag)
            f.write(bytes(25))
        end=f.tell();f.seek(here);f.write(header.pack(end,nprops,len(raw),len(tag)));f.seek(end)
    last=0
    for row in children(27,len(data)):
        write(row);last=row[2]
    f.write(bytes(25))
    # Footer magic precedes a 16-byte alignment pad and the fixed 140-byte tail.
    footer=data[last+25:]
    f.write(footer[:16])
    f.write(bytes((-f.tell())%16))
    f.write(footer[-144:])
    f.close()

write_fbx(root/'Import/Combined_Scene/Combined_Scene.fbx',keep,prototypes)
print('import FBX saved',flush=True)
# Select source meshes classified as pedestrian, road or grass by CARLA's converter.
# Include singleton scene geometry as obstacles and retain original world transforms.
road_ids={i for i,g in geom.items() if re.search(r'Roads?_(Road|Marking|Curb|Gutter|Sidewalk|Crosswalk|Grass)',models[i][0])}
print('navigation road objects',len(road_ids))
navkeep=set()
for i in road_ids|{v[0] for v in groups.values() if len(v)==1}:
    while i and i not in navkeep: navkeep.add(i);i=parents[i]
write_fbx(outdir/'nav_source.fbx',navkeep,{})
print('navigation source saved',flush=True)


