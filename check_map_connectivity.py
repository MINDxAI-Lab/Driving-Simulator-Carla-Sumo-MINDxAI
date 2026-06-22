"""Validate the autopilot guard's criterion: does map.get_topology() show
Map_v1 as DISCONNECTED (>1 connected component)? That's what we'll test in
DualControl before enabling Traffic Manager."""
import time
from collections import Counter

import carla


def log(m):
    print(m, flush=True)


client = carla.Client("localhost", 2000)
client.set_timeout(60.0)
try:
    client.load_world("/Game/Map_v1/Maps/Map_v1/Map_v1")
except Exception as exc:  # noqa: BLE001
    log(f"load: {exc}")
time.sleep(5.0)
m = client.get_world().get_map()
log(f"map={m.name}")

topo = m.get_topology()
log(f"topology segments: {len(topo)}")

parent = {}
def find(x):
    parent.setdefault(x, x)
    root = x
    while parent[root] != root:
        root = parent[root]
    while parent[x] != root:
        parent[x], x = root, parent[x]
    return root

nodes = set()
for a, b in topo:
    na = (a.road_id, a.section_id, a.lane_id)
    nb = (b.road_id, b.section_id, b.lane_id)
    ra, rb = find(na), find(nb)
    if ra != rb:
        parent[ra] = rb
    nodes.add(na)
    nodes.add(nb)

roots = [find(n) for n in nodes]
ncomp = len(set(roots))
sizes = sorted(Counter(roots).values(), reverse=True)
log(f"nodes={len(nodes)}  connected_components={ncomp}")
log(f"component sizes (top 10): {sizes[:10]}")
log(f"=> single connected component? {ncomp <= 1}")
log(f"=> autopilot guard would {'ALLOW' if ncomp <= 1 else 'BLOCK'} Traffic Manager")
log("=== done ===")
