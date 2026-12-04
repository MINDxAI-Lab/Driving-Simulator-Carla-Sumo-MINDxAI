"""Minimal binary-FBX parser: extract all 'Vertices' arrays and report the
vertical-axis range. A bridge = elevated geometry => tall spike on one axis.
If the deleted bridge road is truly gone from the mesh, geometry is ~flat."""
import struct, zlib, sys
import numpy as np

PATH = sys.argv[1] if len(sys.argv) > 1 else r"C:\Users\28984\Desktop\Project\aggressive_driving\Experiment_v2_maps\New RoadRunner Project\Exports\Highway_v1.fbx"

with open(PATH, "rb") as f:
    data = f.read()
print("file size: %.1f MB" % (len(data)/1e6))

assert data[:20] == b"Kaydara FBX Binary  ", "not a binary FBX"
version = struct.unpack("<I", data[23:27])[0]
use64 = version >= 7500
print("FBX version:", version, "| 64-bit offsets:", use64)

verts_arrays = []  # list of np.ndarray (N,3)

def read_property(buf, pos):
    """Return (value_or_None, new_pos). Only decodes 'd' arrays; others skipped."""
    t = buf[pos:pos+1]; pos += 1
    if t in (b"Y",): return None, pos+2
    if t in (b"C",): return None, pos+1
    if t in (b"I",): return None, pos+4
    if t in (b"F",): return None, pos+4
    if t in (b"D",): return None, pos+8
    if t in (b"L",): return None, pos+8
    if t in (b"f", b"d", b"l", b"i", b"b"):
        arrlen, enc, complen = struct.unpack("<III", buf[pos:pos+12]); pos += 12
        raw = buf[pos:pos+complen]; pos += complen
        if t == b"d":
            payload = zlib.decompress(raw) if enc == 1 else raw
            arr = np.frombuffer(payload, dtype="<f8", count=arrlen)
            return arr, pos
        return None, pos
    if t in (b"S", b"R"):
        ln = struct.unpack("<I", buf[pos:pos+4])[0]; pos += 4
        return None, pos+ln
    raise ValueError("unknown prop type %r at %d" % (t, pos))

def walk(buf, pos, end):
    while pos < end:
        if use64:
            endOff, numProps, propLen = struct.unpack("<QQQ", buf[pos:pos+24]); hpos = pos+24
        else:
            endOff, numProps, propLen = struct.unpack("<III", buf[pos:pos+12]); hpos = pos+12
        nameLen = buf[hpos]; hpos += 1
        if endOff == 0:   # null record => end of sibling list
            return
        name = buf[hpos:hpos+nameLen]; hpos += nameLen
        ppos = hpos
        collected = []
        for _ in range(numProps):
            val, ppos = read_property(buf, ppos)
            if val is not None:
                collected.append(val)
        if name == b"Vertices" and collected:
            a = collected[0]
            if a.size % 3 == 0:
                verts_arrays.append(a.reshape(-1, 3))
        # nested records live between end-of-properties and endOff
        nested_start = hpos + propLen
        if nested_start < endOff:
            walk(buf, nested_start, endOff)
        pos = endOff

sys.setrecursionlimit(100000)
walk(data, 27, len(data))

print("Vertices arrays found:", len(verts_arrays))
if not verts_arrays:
    sys.exit("no vertices parsed")

# Per-mesh bounding boxes (each array = one geometry, in its own local space).
print("\n=== per-mesh bounding boxes (sorted by vertex count) ===")
rows = []
for a in verts_arrays:
    rows.append((len(a), a[:,0].min(), a[:,0].max(), a[:,1].min(), a[:,1].max(),
                 a[:,2].min(), a[:,2].max()))
rows.sort(reverse=True)
print(" %8s | %18s | %18s | %18s" % ("nverts", "X min..max", "Y min..max", "Z min..max"))
for n,xm,xM,ym,yM,zm,zM in rows:
    print(" %8d | %8.1f .. %8.1f | %8.1f .. %8.1f | %8.1f .. %8.1f" %
          (n,xm,xM,ym,yM,zm,zM))
