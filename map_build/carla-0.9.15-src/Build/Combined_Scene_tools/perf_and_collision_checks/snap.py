"""Save camera images at spawn points; also test vehicle spawning there.
usage: python snap.py OUTDIR 0,100,200 [--top]"""
import sys, time, queue
import carla

out, spots = sys.argv[1], [int(s) for s in sys.argv[2].split(",")]
top = "--top" in sys.argv
client = carla.Client("127.0.0.1", 2000)
client.set_timeout(120)
world = client.get_world()
sps = world.get_map().get_spawn_points()
bl = world.get_blueprint_library()
for i in spots:
    sp = sps[i % len(sps)]
    v = world.try_spawn_actor(bl.find("vehicle.tesla.model3"), sp)
    v2 = None
    if v is None:
        sp2 = carla.Transform(sp.location + carla.Location(z=0.6), sp.rotation)
        v2 = world.try_spawn_actor(bl.find("vehicle.tesla.model3"), sp2)
    print("spot %d at (%.1f, %.1f, %.2f) yaw %.0f: spawn %s, spawn +0.6m %s" % (
        i, sp.location.x, sp.location.y, sp.location.z, sp.rotation.yaw,
        "ok" if v else "FAIL", "-" if v else ("ok" if v2 else "FAIL")))
    for a in (v, v2):
        if a:
            a.destroy()
    bp = bl.find("sensor.camera.rgb")
    bp.set_attribute("image_size_x", "1280")
    bp.set_attribute("image_size_y", "720")
    if top:
        tf = carla.Transform(sp.location + carla.Location(z=150), carla.Rotation(pitch=-90, yaw=sp.rotation.yaw))
    else:
        tf = carla.Transform(sp.location + carla.Location(z=2.0), sp.rotation)
    cam = world.spawn_actor(bp, tf)
    q = queue.Queue()
    cam.listen(q.put)
    time.sleep(2.0)
    img = None
    while not q.empty():
        img = q.get()
    if img is None:
        img = q.get(timeout=10)
    img.save_to_disk("%s/spot%03d%s.png" % (out, i, "_top" if top else ""))
    cam.stop()
    cam.destroy()
