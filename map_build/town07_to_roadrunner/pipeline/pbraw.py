import struct
def varint(b, i):
    r = s = 0
    while True:
        c = b[i]; i += 1; r |= (c & 0x7f) << s; s += 7
        if not c & 0x80: return r, i
def fields(b, start=0, end=None):
    i = start; end = len(b) if end is None else end; out = []
    while i < end:
        key, i = varint(b, i); fn, wt = key >> 3, key & 7
        if wt == 0: v, i = varint(b, i); out.append((fn, 0, v))
        elif wt == 1: out.append((fn, 1, struct.unpack('<d', b[i:i+8])[0])); i += 8
        elif wt == 5: out.append((fn, 5, struct.unpack('<f', b[i:i+4])[0])); i += 4
        elif wt == 2: ln, i = varint(b, i); out.append((fn, 2, b[i:i+ln])); i += ln
        else: raise ValueError("wire type %d at %d" % (wt, i))
    if i != end: raise ValueError("overrun")
    return out
def dump(b, depth=0, maxd=6, maxrep=3):
    try: fs = fields(b)
    except Exception: return None
    cnt = {}
    lines = []
    for fn, wt, v in fs:
        cnt[fn] = cnt.get(fn, 0) + 1
        if cnt[fn] > maxrep: continue
        if wt == 2:
            sub = dump(v, depth+1, maxd, maxrep) if depth < maxd and len(v) > 0 else None
            if sub is not None and not (all(32 <= c < 127 for c in v) and len(v) > 2):
                lines.append("  "*depth + "%d: {" % fn); lines += sub; lines.append("  "*depth + "}")
            else:
                s = v.decode('utf8', 'replace'); lines.append("  "*depth + "%d: %r" % (fn, s[:100]))
        else: lines.append("  "*depth + "%d: %r" % (fn, v))
    for fn, n in cnt.items():
        if n > maxrep: lines.append("  "*depth + "(field %d repeated %d times)" % (fn, n))
    return lines
