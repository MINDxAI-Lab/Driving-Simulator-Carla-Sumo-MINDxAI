"""Driver for the Town07 asset pipeline (system Python: PIL + numpy).

prep  <export_dir> <assets_root> <jobs.json>
      Convert textures to PNG under <assets_root>/Textures and write the Blender job list.
hdmap <export_dir> <bl_results.json> <assets_root> <project_root> <off_x> <off_y> <out.rrhd> <report.json>
      Build the RoadRunner HD Map with one static object per placement and run numeric checks.
"""
import json, math, os, sys
import numpy as np
from PIL import Image

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import hdmap_writer as W

TERRAIN_TEX = "Grass1_Diff"      # ground look for terrain tiles and the landscape
TERRAIN_TILE_M = 6.0
M = np.diag([1.0, -1.0, 1.0])


def tex_png(tga, tex_dir, keep_alpha, max_size):
    name = os.path.splitext(os.path.basename(tga))[0]
    out = os.path.join(tex_dir, name + (".png"))
    if os.path.exists(out):
        return out
    im = Image.open(tga)
    im = im.convert("RGBA" if keep_alpha else "RGB")
    if max(im.size) > max_size:
        s = max_size / max(im.size)
        im = im.resize((max(1, int(im.size[0] * s)), max(1, int(im.size[1] * s))), Image.LANCZOS)
    im.save(out, optimize=True)
    return out


def prep(export_dir, assets_root, jobs_path, cut_tris=None, offx=0.0, offy=0.0):
    d = json.load(open(os.path.join(export_dir, "t07_export.json")))
    tex_dir = os.path.join(assets_root, "Textures")
    os.makedirs(tex_dir, exist_ok=True)
    mats = d["materials"]
    tex_by_name = {os.path.splitext(os.path.basename(m["texture"]))[0]: m["texture"] for m in mats.values() if m.get("texture")}
    grass_tga = tex_by_name.get(TERRAIN_TEX) or os.path.join(export_dir, "tex", TERRAIN_TEX + ".tga")
    jobs = []

    def spec_for(mp, category, terrain):
        m = mats.get(mp)
        if terrain:
            return {"texture": tex_png(grass_tga, tex_dir, False, 1024), "alpha": False, "two_sided": False}
        if not m:
            return {"color": [0.5, 0.5, 0.5]}
        masked = "MASKED" in m["blend"].upper()
        spec = {"alpha": False, "two_sided": bool(m["two_sided"])}
        if m.get("texture"):
            has_alpha = False
            if masked:
                with Image.open(m["texture"]) as im:
                    has_alpha = im.mode == "RGBA" and im.getchannel("A").getextrema()[0] < 128
            spec["texture"] = tex_png(m["texture"], tex_dir, has_alpha, 2048 if category == "Building" else 1024)
            spec["alpha"] = has_alpha
        else:
            tint = next((v for k, v in m["tints"].items() if k.lower() in ("color", "basecolor", "base color", "tint", "diffuse")), None)
            spec["color"] = tint[:3] if tint else [0.5, 0.5, 0.5]
        return spec

    seen_fbx = {}
    for key, a in d["assets"].items():
        if not a.get("fbx"):
            continue
        terrain = a["category"] == "Terrain"
        slots = {}
        for dflt, eff in zip(a["slot_default"], a["mats"]):
            nm = dflt.split(".")[-1] if dflt else ""
            slots[nm] = spec_for(eff, a["category"], terrain)
        job = {"key": key, "fbx_in": a["fbx"], "fbx_out": os.path.join(assets_root, a["category"], key + ".fbx"),
               "slots": slots, "planar_uv": TERRAIN_TILE_M if terrain else None}
        pls = [p for p in d["placements"] if p["key"] == key]
        if terrain and cut_tris and len(pls) == 1:
            pl = pls[0]
            A = (M @ quat_to_R(*pl["quat"]) @ M) @ np.diag(pl["scale"])
            t = M @ (np.array(pl["loc"]) / 100.0) - np.array([float(offx), float(offy), 0.0])
            job["cut"] = {"tris": cut_tris, "matrix": np.hstack([A, t.reshape(3, 1)]).tolist()}
        jobs.append(job)
    for i, l in enumerate(d["landscapes"]):
        if l.get("fbx"):
            mname = (l.get("material") or "").split(".")[-1]
            jobs.append({"key": "Landscape_%d" % i, "fbx_in": l["fbx"], "fbx_out": os.path.join(assets_root, "Terrain", "Landscape_%d.fbx" % i),
                         "slots": {mname: spec_for(l.get("material"), "Terrain", True)}, "slot_any": True, "max_tris": 250000,
                         "planar_uv": TERRAIN_TILE_M})
    json.dump({"assets": jobs}, open(jobs_path, "w"), indent=1)
    print("jobs:", len(jobs), "textures:", len(os.listdir(tex_dir)))


def quat_to_R(x, y, z, w):
    n = math.sqrt(x * x + y * y + z * z + w * w) or 1.0
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def euler_zyx(R):
    p = math.asin(max(-1.0, min(1.0, -R[2, 0])))
    h = math.atan2(R[1, 0], R[0, 0])
    r = math.atan2(R[2, 1], R[2, 2])
    return r, p, h


def hdmap(export_dir, bl_results, assets_root, project_root, offx, offy, out_rrhd, report_path):
    d = json.load(open(os.path.join(export_dir, "t07_export.json")))
    bl = json.load(open(bl_results))
    rel_root = os.path.relpath(assets_root, project_root).replace("\\", "/")
    report = {"axis_check": [], "errors": {k: v["error"][:300] for k, v in bl.items() if "error" in v}}
    types, objs, type_ids = [], [], {}
    # axis check: blender bbox should equal UE bbox mapped by M/100
    for key, a in d["assets"].items():
        r = bl.get(key)
        if not r or "bbox" not in r:
            continue
        ue = np.array(a["ue_bbox"]) / 100.0
        exp_min = np.array([ue[0][0], -ue[1][1], ue[0][2]]); exp_max = np.array([ue[1][0], -ue[0][1], ue[1][2]])
        got_min, got_max = np.array(r["bbox"][0]), np.array(r["bbox"][1])
        dev = float(max(np.abs(exp_min - got_min).max(), np.abs(exp_max - got_max).max()))
        report["axis_check"].append([key, round(dev, 4)])

    def type_for(key, cat):
        if key not in type_ids:
            tid = "t07_" + key
            type_ids[key] = tid
            types.append(W.static_object_type(tid, "%s/%s/%s.fbx" % (rel_root, cat, key)))
        return type_ids[key]

    boxes = []
    n_mirror = 0
    all_pl = list(d["placements"])
    for i, l in enumerate(d["landscapes"]):
        all_pl.append({"key": "Landscape_%d" % i, "loc": [0, 0, 0], "quat": [0, 0, 0, 1], "scale": [1, 1, 1], "landscape": True})
    for k, pl in enumerate(all_pl):
        key = pl["key"]
        r = bl.get(key)
        if not r or "bbox" not in r:
            continue
        cat = "Terrain" if pl.get("landscape") else d["assets"][key]["category"]
        bmin, bmax = np.array(r["bbox"][0]), np.array(r["bbox"][1])
        c_local = (bmin + bmax) / 2.0
        half = (bmax - bmin) / 2.0
        s = np.array(pl["scale"], dtype=float)
        if np.prod(np.sign(s)) < 0:
            n_mirror += 1
        R_ue = quat_to_R(*pl["quat"])
        Rp = M @ R_ue @ M
        t = M @ (np.array(pl["loc"]) / 100.0)
        center = t + Rp @ (s * c_local)
        dims = np.maximum(np.abs(s) * half, 0.005)
        roll, pitch, head = euler_zyx(Rp)
        center_local = center - np.array([offx, offy, 0.0])
        objs.append(W.static_object("t07_%s_%d" % (key, k), tuple(center_local), tuple(dims), roll, pitch, head,
                                    type_for(key, cat), metadata=[("carla_mesh", key)]))
        boxes.append((k, center, Rp, dims))
    lo = np.min([b[1] - np.abs(b[2]) @ b[3] for b in boxes], axis=0) - np.array([offx, offy, 0])
    hi = np.max([b[1] + np.abs(b[2]) @ b[3] for b in boxes], axis=0) - np.array([offx, offy, 0])
    W.write(out_rrhd, W.PROJ_XODR, types, objs, bounds=(tuple(lo), tuple(hi)))
    # validation 1: oriented box AABB vs UE actor bounds (converted to xodr frame)
    byk = {b[0]: b for b in boxes}
    vres = []
    for v in d["validation"]:
        b = byk.get(v["idx"])
        if not b:
            continue
        _, c, Rp, dims = b
        ext = np.abs(Rp) @ dims
        uo = np.array(v["aabb_origin"]) / 100.0; ue = np.array(v["aabb_extent"]) / 100.0
        uo = M @ uo
        vres.append([v["key"], round(float(np.abs(c - uo).max()), 3), round(float(np.abs(ext - ue).max()), 3)])
    report["validation_box_vs_ue_bounds"] = vres
    report["n_objects"] = len(objs); report["n_types"] = len(types); report["mirrored_placements"] = n_mirror
    report["bounds_local"] = [lo.tolist(), hi.tolist()]
    json.dump(report, open(report_path, "w"), indent=1)
    print("objects", len(objs), "types", len(types), "mirrored", n_mirror)
    ax = sorted(report["axis_check"], key=lambda x: -x[1])[:5]
    print("axis check worst:", ax)
    if vres:
        print("validation center dev max %.3f m, extent dev max %.3f m over %d actors" % (
            max(x[1] for x in vres), max(x[2] for x in vres), len(vres)))
        print("worst:", sorted(vres, key=lambda x: -max(x[1], x[2]))[:5])
    if report["errors"]:
        print("blender errors:", list(report["errors"].items())[:5])


if __name__ == "__main__":
    if sys.argv[1] == "prep":
        prep(*sys.argv[2:])
    else:
        a = sys.argv[2:]
        hdmap(a[0], a[1], a[2], a[3], float(a[4]), float(a[5]), a[6], a[7])
