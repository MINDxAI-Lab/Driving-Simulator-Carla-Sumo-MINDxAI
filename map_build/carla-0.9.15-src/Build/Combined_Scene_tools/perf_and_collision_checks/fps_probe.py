"""Measure CARLA server frame rate (async mode) on a map, with and without the
experiment's camera set (3840x720 driver view + three 640x360 mirrors).

usage: python fps_probe.py --map Combined_Scene --spots 0,50,150 [--cams] [--secs 10]
"""
import argparse, subprocess, statistics, threading, time
import carla

ap = argparse.ArgumentParser()
ap.add_argument("--host", default="127.0.0.1")
ap.add_argument("--port", type=int, default=2000)
ap.add_argument("--map", default=None)
ap.add_argument("--spots", default="0")
ap.add_argument("--cams", action="store_true")
ap.add_argument("--secs", type=float, default=8.0)
ap.add_argument("--z", type=float, default=2.0)
args = ap.parse_args()

client = carla.Client(args.host, args.port)
client.set_timeout(300.0)
world = client.get_world()
if args.map and not world.get_map().name.endswith(args.map):
    t0 = time.time()
    world = client.load_world(args.map)
    print("loaded %s in %.0f s" % (world.get_map().name, time.time() - t0))
s = world.get_settings()
print("map", world.get_map().name, "sync", s.synchronous_mode, "no_render", s.no_rendering_mode)
sps = world.get_map().get_spawn_points()
print("spawn points", len(sps))


def gpu_sample(stop, out):
    while not stop.is_set():
        try:
            r = subprocess.run(["nvidia-smi", "--query-gpu=utilization.gpu,clocks.gr",
                                "--format=csv,noheader,nounits"], capture_output=True, text=True, timeout=5)
            u, c = r.stdout.strip().split(",")
            out.append((float(u), float(c)))
        except Exception:
            pass
        time.sleep(0.5)


def measure(label, cam_counts=None):
    frames = []
    cb = world.on_tick(lambda snap: frames.append(snap.timestamp.delta_seconds))
    stop, g = threading.Event(), []
    th = threading.Thread(target=gpu_sample, args=(stop, g), daemon=True)
    time.sleep(2.0)  # settle (streaming, shader warm-up)
    frames.clear()
    if cam_counts is not None:
        for k in cam_counts:
            cam_counts[k] = 0
    th.start()
    t0 = time.time()
    time.sleep(args.secs)
    wall = time.time() - t0
    stop.set()
    world.remove_on_tick(cb)
    n = len(frames)
    fps = n / wall if wall else 0
    med = statistics.median(frames) * 1000 if frames else float("nan")
    p95 = sorted(frames)[int(0.95 * (n - 1))] * 1000 if frames else float("nan")
    gu = statistics.mean(x[0] for x in g) if g else float("nan")
    line = "%-28s server %.1f fps  frame median %.1f ms  p95 %.1f ms  GPU %.0f%%" % (label, fps, med, p95, gu)
    if cam_counts is not None:
        line += "  cam fps " + " ".join("%s=%.1f" % (k, v / wall) for k, v in cam_counts.items())
    print(line, flush=True)


spec = world.get_spectator()
actors = []
try:
    for idx in [int(i) for i in args.spots.split(",")]:
        sp = sps[idx % len(sps)]
        tf = carla.Transform(sp.location + carla.Location(z=args.z), sp.rotation)
        if not args.cams:
            spec.set_transform(tf)
            measure("spot %d spectator" % idx)
            continue
        bl = world.get_blueprint_library()
        veh = world.try_spawn_actor(bl.find("vehicle.tesla.model3"), sp)
        if veh is None:
            print("spot %d: spawn failed" % idx)
            continue
        actors.append(veh)
        spec.set_transform(tf)
        counts = {"main": 0, "rear": 0, "left": 0, "right": 0}
        def mk(k):
            def f(img):
                counts[k] += 1
            return f
        cams = [("main", 3840, 720, 90, carla.Transform(carla.Location(x=0.0, y=-0.3, z=1.18))),
                ("rear", 640, 360, 60, carla.Transform(carla.Location(x=-0.5, z=2.0), carla.Rotation(pitch=-7, yaw=180))),
                ("left", 640, 360, 60, carla.Transform(carla.Location(x=0.75, y=-1.15, z=1.1), carla.Rotation(pitch=-2, yaw=193))),
                ("right", 640, 360, 60, carla.Transform(carla.Location(x=0.75, y=1.15, z=1.1), carla.Rotation(pitch=-2, yaw=167)))]
        for k, w, h, fov, t in cams:
            bp = bl.find("sensor.camera.rgb")
            bp.set_attribute("image_size_x", str(w))
            bp.set_attribute("image_size_y", str(h))
            bp.set_attribute("fov", str(fov))
            c = world.spawn_actor(bp, t, attach_to=veh)
            c.listen(mk(k))
            actors.append(c)
        measure("spot %d ego+4 cameras" % idx, counts)
        for a in reversed(actors):
            if a.type_id.startswith("sensor"):
                a.stop()
            a.destroy()
        actors.clear()
finally:
    for a in actors:
        try:
            a.destroy()
        except Exception:
            pass
