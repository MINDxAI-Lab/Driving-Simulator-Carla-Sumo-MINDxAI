"""Editor commandlet: trace across every driving-lane sample at 0.5 / 1.0 / 1.5 m
above the road (simple collision, like a vehicle body) and list the components
that block. A hit far outside the component's render bounds marks broken
collision. Env FB_DIR (folder with lane_samples.json), SCAN_OUT (json)."""
import json, os, collections
import unreal as u

D = os.environ["FB_DIR"]
E = u.EditorLevelLibrary
assert E.load_level("/Game/Combined_Scene/Maps/Combined_Scene/Combined_Scene")
world = E.get_editor_world()
samples = json.load(open(os.path.join(D, "lane_samples.json")))
by = collections.defaultdict(lambda: {"n": 0, "outside": 0, "ex": None})
blocked = 0
for x, y, z, rx, ry, w, road, lane in samples:
    half = w / 2.0 - 0.2
    hit_here = False
    for h in (0.5, 1.0, 1.5):
        a = u.Vector((x - rx * half) * 100, (y - ry * half) * 100, (z + h) * 100)
        b = u.Vector((x + rx * half) * 100, (y + ry * half) * 100, (z + h) * 100)
        r = u.SystemLibrary.line_trace_multi(world, a, b, u.TraceTypeQuery.TRACE_TYPE_QUERY1, False, [], u.DrawDebugTrace.NONE, True)
        hits = list(r) if r is not None else []
        for hr in hits:
            t = hr.to_tuple()
            if not t[0]:
                continue
            actor, comp, item = t[9], t[10], t[12]
            if comp is None:
                continue
            mesh = comp.static_mesh.get_name() if hasattr(comp, "static_mesh") and comp.static_mesh else "?"
            key = "%s | %s | %s" % (actor.get_actor_label() if actor else "?", comp.get_class().get_name(), mesh)
            loc = t[4]
            o, ext = actor.get_actor_bounds(False) if actor else (u.Vector(0, 0, 0), u.Vector(0, 0, 0))
            outside = (abs(loc.x - o.x) > ext.x + 200 or abs(loc.y - o.y) > ext.y + 200 or abs(loc.z - o.z) > ext.z + 200)
            d = by[key]
            d["n"] += 1
            d["outside"] += 1 if outside else 0
            if d["ex"] is None:
                d["ex"] = [x, y, z, road, lane, h]
            hit_here = True
    blocked += 1 if hit_here else 0
res = sorted(([k, v["n"], v["outside"], v["ex"]] for k, v in by.items()), key=lambda r: -r[1])
json.dump({"samples": len(samples), "blocked_samples": blocked, "components": res}, open(os.environ["SCAN_OUT"], "w"), indent=1)
u.log("LANE_SCAN samples=%d blocked=%d components=%d" % (len(samples), blocked, len(res)))
for k, n, out, ex in res[:25]:
    u.log("LANE_SCAN %5d hits (%5d outside bounds)  %s  e.g. %s" % (n, out, k, ex))
