from pathlib import Path
import subprocess, os
out=Path(__file__).resolve().parent
root=out.parents[1]
src=root/'Build/recast-src'
work=out/'recast_fast'
work.mkdir(exist_ok=True)
p=src/'RecastBuilder/Source/Sample_TileMesh.cpp'
s=p.read_text()
s=s.replace('#include <math.h>','// Local build: spatially index material triangles for a single input mesh.\n#include <algorithm>\n#include <map>\n#include <vector>\n#include <utility>\n#include <math.h>')
old='for (int i=0; i<m_geom->getMesh()->getTriCount(); ++i)'
assert s.count(old)==1
s=s.replace(old,'''// Preserve source face order and limit work to faces overlapping the heightfield.
        static std::map<std::pair<int,int>, std::vector<int>> columns;
        static const void* indexed = nullptr;
        auto cell=[](float value){ return (int)floor(value/48.0f); };
        if(indexed != tri){
            indexed=tri;
            columns.clear();
            for(int face=0; face<ntris; ++face){
                if(!mats[face]) continue;
                const float *a=verts+3*tri[3*face], *b=verts+3*tri[3*face+1], *c=verts+3*tri[3*face+2];
                int xmin=cell(std::min(a[0],std::min(b[0],c[0]))), xmax=cell(std::max(a[0],std::max(b[0],c[0])));
                int zmin=cell(std::min(a[2],std::min(b[2],c[2]))), zmax=cell(std::max(a[2],std::max(b[2],c[2])));
                for(int x=xmin;x<=xmax;++x) for(int z=zmin;z<=zmax;++z) columns[{x,z}].push_back(face);
            }
        }
        std::vector<int> candidates;
        for(int x=cell(m_chf->bmin[0]-m_chf->cs);x<=cell(m_chf->bmax[0]+m_chf->cs);++x)
            for(int z=cell(m_chf->bmin[2]-m_chf->cs);z<=cell(m_chf->bmax[2]+m_chf->cs);++z){
                auto it=columns.find({x,z});
                if(it!=columns.end()) candidates.insert(candidates.end(),it->second.begin(),it->second.end());
            }
        std::sort(candidates.begin(),candidates.end());
        candidates.erase(std::unique(candidates.begin(),candidates.end()),candidates.end());
        for (int i : candidates)''')
(work/p.name).write_text(s)
args=['/nologo','/EHsc','/O2','/MP','/MD','/DNDEBUG','/DWIN32','/D_CRT_SECURE_NO_WARNINGS']
parts=['Recast','Detour','DetourCrowd','DetourTileCache','DebugUtils','RecastBuilder']
args+=['/I"'+str(src/part/'Include')+'"' for part in parts]
args+=['/I"'+str(src/'RecastBuilder/Contrib/fastlz')+'"','/I"'+str(src/'RecastBuilder/Contrib/stb_truetype')+'"']
args+=['"'+str(q)+'"' for q in (src/'RecastBuilder/Source').glob('*.cpp') if q.name!=p.name]
args+=['"'+str(work/p.name)+'"','"'+str(src/'RecastBuilder/Contrib/fastlz/fastlz.c')+'"','/Fe:NavFast.exe','/link']
args+=['"'+str(root/'Build/recast-install/lib'/(name+'.lib'))+'"' for name in parts if name!='RecastBuilder']
(work/'compile.rsp').write_text('\n'.join(args))

