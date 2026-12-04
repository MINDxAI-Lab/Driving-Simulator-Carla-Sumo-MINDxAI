import sys, os, math, statistics, xml.etree.ElementTree as ET
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__))); from pbraw import *
xodr, rrhd = sys.argv[1], sys.argv[2]
r = ET.parse(xodr).getroot()
def road_pose(rd, s):
    for g in rd.findall('planView/geometry'):
        s0 = float(g.get('s')); L = float(g.get('length'))
        if s0 - 1e-6 <= s <= s0 + L + 1e-6:
            x = float(g.get('x')); y = float(g.get('y')); h = float(g.get('hdg')); ds = s - s0; c = g[0]
            if c.tag == 'line': return x + ds*math.cos(h), y + ds*math.sin(h), h
            k = float(c.get('curvature')); h2 = h + k*ds
            return x + (math.sin(h2)-math.sin(h))/k, y - (math.cos(h2)-math.cos(h))/k, h2
pos = {}
for rd in r.findall('road'):
    for o in rd.iter('object'):
        s = float(o.get('s')); t = float(o.get('t')); p = road_pose(rd, s)
        if p: x, y, h = p; pos[o.get('id')] = (x - t*math.sin(h), y + t*math.cos(h))
def sub(v): return {a: x for a, w, x in fields(v)}
b = open(rrhd, 'rb').read(); hl, i = varint(b, 0); body = b[i+hl:]
dx, dy = [], []
for fn, wt, v in fields(body):
    if fn != 11: continue
    f = fields(v); meta = {}
    for a, w, x in f:
        if a == 4: kv = sub(x); meta[kv.get(1, b'').decode()] = kv.get(2, b'').decode()
    oid = meta.get('OpenDRIVE_id')
    if oid not in pos: continue
    g = sub([x for a, w, x in f if a == 2][0]); c = sub(g[1])
    dx.append(pos[oid][0] - c.get(1, 0.0)); dy.append(pos[oid][1] - c.get(2, 0.0))
print("%.4f %.4f %d %.4f" % (statistics.median(dx), statistics.median(dy), len(dx), max(max(dx)-min(dx), max(dy)-min(dy))))
