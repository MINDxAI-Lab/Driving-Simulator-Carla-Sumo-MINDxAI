"""Minimal RoadRunner HD Map (.rrhd) writer: varint(len(header)) + Header + HDMap (static objects only)."""
import struct
def _varint(n):
    out = bytearray()
    while True:
        b = n & 0x7f; n >>= 7
        if n: out.append(b | 0x80)
        else: out.append(b); return bytes(out)
def _key(fn, wt): return _varint((fn << 3) | wt)
def f_bytes(fn, b): return _key(fn, 2) + _varint(len(b)) + b
def f_str(fn, s): return f_bytes(fn, s.encode('utf-8'))
def f_double(fn, v): return _key(fn, 1) + struct.pack('<d', float(v))
def _vec3(x, y, z): return f_double(1, x) + f_double(2, y) + f_double(3, z)
def static_object_type(type_id, asset_path):
    return f_str(1, type_id) + f_bytes(2, f_str(1, asset_path))
def static_object(obj_id, center, half_dims, roll, pitch, heading, type_id, metadata=()):
    geo = (f_bytes(1, _vec3(*center)) + f_bytes(2, _vec3(*half_dims)) +
           f_bytes(3, f_bytes(1, f_double(1, roll) + f_double(2, pitch) + f_double(3, heading))))
    out = f_str(1, obj_id) + f_bytes(2, geo) + f_bytes(3, f_str(1, type_id))
    for k, v in metadata: out += f_bytes(4, f_str(1, k) + f_str(2, v))
    return out
def write(path, projection, types, objects, bounds=None):
    header = f_bytes(2, f_str(1, projection))
    if bounds:
        (x0, y0, z0), (x1, y1, z1) = bounds
        header += f_bytes(3, f_bytes(1, f_bytes(1, _vec3(x0, y0, z0)) + f_bytes(2, _vec3(x1, y1, z1))))
    body = b''.join(f_bytes(10, t) for t in types) + b''.join(f_bytes(11, o) for o in objects)
    with open(path, 'wb') as f: f.write(_varint(len(header)) + header + body)
PROJ_XODR = "+proj=tmerc +lat_0=0 +lon_0=0 +k=1 +x_0=0 +y_0=0 +datum=WGS84"
