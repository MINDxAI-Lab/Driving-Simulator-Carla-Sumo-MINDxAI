import carla, json, math, os, queue, time, sys
from pathlib import Path
from PIL import Image
import numpy as np

folder=Path(__file__).parent
client=carla.Client('127.0.0.1',2650)
client.set_timeout(8.0)
for _ in range(75):
    try:
        ver=client.get_server_version();break
    except RuntimeError:time.sleep(1.)
else:raise RuntimeError('Isolated server did not start.')
target='/Game/Combined_Scene/Maps/Combined_Scene/Combined_Scene'
client.set_timeout(240)
initial_map=client.get_world().get_map().name
print('STARTUP_MAP',initial_map,flush=True)
maps=client.get_available_maps()
print('MAP_LIST', [m for m in maps if 'Combined_Scene' in m],flush=True)
assert target in maps
client.set_timeout(240)
w=client.load_world(target)
m=w.get_map()
assert m.name.endswith('Combined_Scene/Maps/Combined_Scene/Combined_Scene'),m.name
spawns=m.get_spawn_points()
count=len(m.get_topology())
assert count==1201 and spawns,(count,len(spawns))
print('LOADED',ver,m.name,len(spawns),count,flush=True)
nav=None
for _ in range(30):
    nav=w.get_random_location_from_navigation()
    if nav: break
print('NAV',nav,flush=True)
settings=w.get_settings();settings.synchronous_mode=True;settings.fixed_delta_seconds=.05
w.apply_settings(settings)
bp=w.get_blueprint_library().find('vehicle.tesla.model3')
camera_bp=w.get_blueprint_library().find('sensor.camera.rgb')
camera_bp.set_attribute('image_size_x','800');camera_bp.set_attribute('image_size_y','450')
report={'server':ver,'startup_map':initial_map,'map':m.name,'spawn_points':len(spawns),'topology_segments':count,'pedestrian_navigation_sample':str(nav) if nav else None,'drive_tests':[]}
w.set_weather(carla.WeatherParameters.ClearNoon)
for idx in [0,len(spawns)//3,2*len(spawns)//3, len(spawns)//2, len(spawns)-1]:
    vehicle=None;camera=None
    try:
        spawn=spawns[idx]
        vehicle=w.try_spawn_actor(bp,spawn)
        if vehicle is None:continue
        for _ in range(32):w.tick()
        start=vehicle.get_location(); frames=queue.Queue(5)
        if not report['drive_tests']:
            camera=w.spawn_actor(camera_bp,carla.Transform(carla.Location(x=-5.5,z=3.1),carla.Rotation(pitch=-12)),attach_to=vehicle)
            def on_frame(frame):
                if frames.full():
                    try:frames.get_nowait()
                    except queue.Empty:pass
                frames.put_nowait(frame)
            camera.listen(on_frame)
        vehicle.apply_control(carla.VehicleControl(throttle=.55))
        for _ in range(75):w.tick()
        end=vehicle.get_location()
        dist=math.hypot(end.x-start.x,end.y-start.y); dz=end.z-start.z
        print('DRIVE',idx,dist,dz,start,end,flush=True)
        if dist<=2 or abs(dz)>=4:continue
        item={'spawn_index':idx,'horizontal_metres':round(dist,2),'vertical_change_metres':round(dz,2)}
        if camera:
            frame=frames.get(timeout=12)
            rgb=np.frombuffer(frame.raw_data,dtype=np.uint8).reshape((frame.height,frame.width,4))[:,:,2::-1]
            assert rgb.std()>5,'RGB image is blank'
            Image.fromarray(rgb).save(folder/'driving_check.jpg',quality=90)
            item['camera_frame']=frame.frame
        report['drive_tests'].append(item)
        if len(report['drive_tests'])>=3:break
    finally:
        if camera:camera.stop();camera.destroy()
        if vehicle:vehicle.destroy()
        w.tick()
assert report['drive_tests'],'No successful sustained drive'
(folder/'runtime_verified.json').write_text(json.dumps(report,indent=2))
print(json.dumps(report),flush=True)
