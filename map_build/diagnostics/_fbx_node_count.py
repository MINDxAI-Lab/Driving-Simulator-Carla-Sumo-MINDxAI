"""Count FBX node types (Model placements, Geometry defs) to detect a
duplicated scene. If Highway_v1 has ~2x the Models of Map_v1 -> scene doubled."""
import struct, sys
from collections import Counter

def count(path):
    with open(path, "rb") as f:
        data = f.read()
    version = struct.unpack("<I", data[23:27])[0]
    use64 = version >= 7500
    names = Counter()
    model_objnames = Counter()  # the actual object names of Model nodes

    def skip_prop(buf, pos):
        t = buf[pos:pos+1]; pos += 1
        if t == b"Y": return pos+2
        if t == b"C": return pos+1
        if t in (b"I", b"F"): return pos+4
        if t in (b"D", b"L"): return pos+8
        if t in (b"f", b"d", b"l", b"i", b"b"):
            arrlen, enc, complen = struct.unpack("<III", buf[pos:pos+12]); return pos+12+complen
        if t in (b"S", b"R"):
            ln = struct.unpack("<I", buf[pos:pos+4])[0]; return pos+4+ln
        raise ValueError("bad prop %r" % t)

    def read_str_prop(buf, pos):
        # returns (string or None, newpos) for first property if it's S
        t = buf[pos:pos+1]
        if t == b"S":
            ln = struct.unpack("<I", buf[pos+1:pos+5])[0]
            return buf[pos+5:pos+5+ln], pos+5+ln
        return None, skip_prop(buf, pos)

    def walk(buf, pos, end):
        while pos < end:
            if use64:
                endOff, numProps, propLen = struct.unpack("<QQQ", buf[pos:pos+24]); hpos = pos+24
            else:
                endOff, numProps, propLen = struct.unpack("<III", buf[pos:pos+12]); hpos = pos+12
            nameLen = buf[hpos]; hpos += 1
            if endOff == 0:
                return
            name = buf[hpos:hpos+nameLen]; hpos += nameLen
            names[name] += 1
            ppos = hpos
            first_str = None
            for i in range(numProps):
                if i == 0:
                    first_str, ppos = read_str_prop(buf, ppos)
                else:
                    ppos = skip_prop(buf, ppos)
            if name == b"Model" and first_str:
                # object name like b"meshname\x00\x01Model"
                base = first_str.split(b"\x00")[0]
                model_objnames[base] += 1
            nested_start = hpos + propLen
            if nested_start < endOff:
                walk(buf, nested_start, endOff)
            pos = endOff

    sys.setrecursionlimit(100000)
    walk(data, 27, len(data))
    return names, model_objnames

import os
for path in sys.argv[1:]:
    names, models = count(path)
    print("=== %s ===" % os.path.basename(path))
    for k in (b"Model", b"Geometry", b"Vertices", b"Material", b"Texture"):
        print("  %-10s : %d" % (k.decode(), names.get(k, 0)))
    print("  distinct Model object-names: %d" % len(models))
    dups = {k: v for k, v in models.items() if v > 1}
    print("  Model names placed >1x: %d  (e.g. %s)" %
          (len(dups), ", ".join("%s:%d" % (k.decode(errors='replace'), v)
                                 for k, v in list(dups.items())[:5])))
    print()
