from pathlib import Path
import struct
import collections
import re

root=Path(__file__).resolve().parents[2]
source=root/'Combined_Scene/Combined_Scene.fbx'
data=source.read_bytes()
header=struct.Struct('<QQQB')

def children(start,end):
    while start+25<=end:
        stop,count,size,n=header.unpack_from(data,start)
        if not stop: break
        label=data[start+25:start+25+n]
        yield label,start,stop,start+25+n,size
        start=stop

def props(pos,size):
    stop=pos+size
    out=[]
    while pos<stop:
        t=chr(data[pos]);pos+=1
        if t in 'SR':
            n,=struct.unpack_from('<I',data,pos);pos+=4
            val=data[pos:pos+n];pos+=n
        else:
            fmt={'L':'q','I':'i','C':'?','D':'d','F':'f','Y':'h'}[t]
            val,=struct.unpack_from('<'+fmt,data,pos);pos+=struct.calcsize('<'+fmt)
        out.append(val)
    return out

def top(tag):
    return next(row for row in children(27,len(data)) if row[0]==tag)
def sub(row):
    tag,start,end,p,size=row
    return children(p+size,end)
def rowvals(row):
    return props(row[3],row[4])
def objname(raw):
    return raw.split(b'\0\1')[0].decode('utf8',errors='replace')

if __name__=='__main__':
    c=collections.Counter(); mat=collections.Counter(); transforms={}; samples=[]
    for row in sub(top(b'Objects')):
        if row[0]==b'Model':
            for r in sub(row):
                if r[0]==b'Properties70':
                    for q in sub(r):
                        a=rowvals(q); k=a[0]
                        if k in (b'Lcl Translation',b'Lcl Scaling',b'Lcl Rotation'): continue
                        transforms.setdefault(k,collections.Counter())[str(a[4:])]+=1
        if row[0]==b'Geometry':
            vals=rowvals(row)
            n=objname(vals[1])
            c[re.sub(r'\d+','#',n)]+=1
        if row[0]==b'Video' and len(samples)<3:
            samples.append([(k[0],rowvals(k) if k[0] in (b'FileName',b'RelativeFilename') else k[4]) for k in sub(row)])
    print('Transform extras',[(k, v.most_common(4)) for k,v in transforms.items()])
    print('geometry',c.most_common(35))
    print('video',samples)

