import carla, json
c = carla.Client("127.0.0.1", 2000); c.set_timeout(120)
m = c.get_world().get_map()
out = []
for wp in m.generate_waypoints(5.0):
    if wp.lane_type != carla.LaneType.Driving:
        continue
    L = wp.transform.location; r = wp.transform.get_right_vector()
    out.append([round(L.x, 2), round(L.y, 2), round(L.z, 2), round(r.x, 4), round(r.y, 4), round(wp.lane_width, 2), wp.road_id, wp.lane_id])
json.dump(out, open("lane_samples.json", "w"))
print(len(out))
