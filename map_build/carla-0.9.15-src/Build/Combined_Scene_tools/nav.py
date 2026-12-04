import os, sys, struct, zlib, json, collections, subprocess, shutil
from pathlib import Path
import numpy as np
from PIL import Image, ImageDraw
from scipy.spatial.transform import Rotation
from scipy.ndimage import maximum_filter
from fbx_data import *
out=Path(__file__).parent
# The compact FBX preserves source coordinates of all singleton meshes, and each duplicate placement
# is listed in the Unreal-coordinate manifest. Read the original source for exact transforms.
exec((out/'compact.py').read_text().split('keep=set();')[0])
def unpack_array(row,dtype):
    _,_,_,p,n=row
    count,codec,length=struct.unpack_from('<III',data,p+1)
    payload=data[p+13:p+13+length]
    return np.frombuffer(zlib.decompress(payload) if codec else payload,dtype=dtype,count=count)
geometry={}
for row in sub(top(b'Objects')):
    if row[0]!=b'Geometry':continue
    sections={q[0]:q for q in sub(row)}
    pts=unpack_array(sections[b'Vertices'],'<f8').reshape(-1,3)
    ix=unpack_array(sections[b'PolygonVertexIndex'],'<i4').copy()
    ends=np.flatnonzero(ix<0)
    ix[ends]=~ix[ends]
    if len(ix)==3*len(ends) and np.all(ends%3==2):
        tris=ix.reshape(-1,3)
    else:
        polys=np.split(ix,ends[:-1]+1)
        tris=np.array([(p[0],p[j],p[j+1]) for p in polys for j in range(1,len(p)-1)],dtype=np.int32)
    geometry[rowvals(row)[0]]=(pts,tris)
def material(i):
    for key,val in [('Road','road'),('Marking','road'),('Curb','road'),('Gutter','road'),('Sidewalk','sidewalk'),('Crosswalk','crosswalk'),('Grass','grass')]:
        if re.search('Roads?_'+key,models[i][0]):return val
    return 'block'
def world(i):
    m=matrix(i);v,t=geometry[geom[i]]
    return v@m[:3,:3].T+m[:3,3],t
roads=[i for i in geom if material(i)!='block']
roadpts=np.concatenate([world(i)[0][:,:2] for i in roads])
step=2.
lo=np.floor(roadpts.min(axis=0)/step).astype(int)-5
hi=np.ceil(roadpts.max(axis=0)/step).astype(int)+5
width,height=(hi-lo+1).tolist()
im=Image.new('L',(width,height));draw=ImageDraw.Draw(im)
for i in roads:
    v,t=world(i);pix=np.floor(v[:,:2]/step).astype(int)-lo
    for tri in pix[t]: draw.polygon([tuple(x) for x in tri.tolist()],fill=1)
mask=maximum_filter(np.asarray(im,dtype=np.uint8),size=7)
sat=np.pad(mask.astype(np.int64).cumsum(0).cumsum(1),((1,0),(1,0)))
def overlaps(vmin,vmax):
    a=np.floor(vmin/step).astype(int)-lo
    b=np.floor(vmax/step).astype(int)-lo+1
    a=np.clip(a,[0,0],[width,height]);b=np.clip(b,[0,0],[width,height])
    return sat[b[...,1],b[...,0]]-sat[a[...,1],b[...,0]]-sat[b[...,1],a[...,0]]+sat[a[...,1],a[...,0]]>0
cache={}
for g,(v,t) in geometry.items():
    p=v.min(axis=0);q=v.max(axis=0)
    cache[g]=np.array([[x,y,z] for x in (p[0],q[0]) for y in (p[1],q[1]) for z in (p[2],q[2])])
# Two-stage spatial filter retains every blocker triangle whose bounds intersect the buffered
# road/sidewalk footprint, including repeated buildings, trees, barriers and parked vehicles.
obj=out/'Combined_Scene.obj';offset=1;nf=0;by=collections.Counter();selected=0
with obj.open('w',buffering=8<<20) as f:
    for i in sorted(geom,key=lambda i:material(i)!='block'):
        m=matrix(i);corners=cache[geom[i]]@m[:3,:3].T+m[:3,3]
        if not overlaps(corners[:,:2].min(0),corners[:,:2].max(0)):continue
        v,t=world(i);mat=material(i)
        if mat=='block':
            xy=v[t,:2]
            t=t[overlaps(xy.min(1),xy.max(1))]
        if not len(t):continue
        if np.linalg.det(m[:3,:3])<0:t=t[:,::-1]
        used,ix=np.unique(t,return_inverse=True);faces=ix.reshape(-1,3)+offset
        pts=v[used][:,[0,2,1]].copy();pts[:,2]*=-1
        f.write('usemtl '+mat+'\n')
        f.writelines('v %.5f %.5f %.5f\n'%tuple(p) for p in pts)
        f.writelines('f %d %d %d\n'%tuple(face) for face in faces)
        offset+=len(pts);nf+=len(t);selected+=1;by[mat]+=len(t)
print('Nav input',selected,'objects',nf,'faces',by,flush=True)
with (out/'recast.log').open('w') as log:
    proc=subprocess.run([str(root/'Util/DockerUtils/dist/RecastBuilder.exe'),obj.name],cwd=out,stdout=log,stderr=subprocess.STDOUT)
nav=out/'Combined_Scene.bin'
assert nav.exists() and nav.stat().st_size>40,(proc.returncode,nav)
dest=root/'Unreal/CarlaUE4/Content/Combined_Scene/Maps/Combined_Scene/Nav'
dest.mkdir(exist_ok=True,parents=True);shutil.copy2(nav,dest/nav.name)
print('Nav complete',nav.stat().st_size,flush=True)
