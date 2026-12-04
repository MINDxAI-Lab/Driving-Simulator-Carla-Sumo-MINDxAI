"""Render preview images of the RoadRunner-exported Town07 scene (headless Blender)."""
import bpy, sys, math
from mathutils import Vector

a = sys.argv[sys.argv.index('--') + 1:]
src, out_prefix = a[0], a[1]
bpy.ops.wm.read_factory_settings(use_empty=True)
bpy.ops.import_scene.fbx(filepath=src)
scn = bpy.context.scene

# alpha-clip every material that has an alpha link, and show both sides
for m in bpy.data.materials:
    if not m.use_nodes:
        continue
    bsdf = next((n for n in m.node_tree.nodes if n.type == 'BSDF_PRINCIPLED'), None)
    if bsdf and bsdf.inputs['Alpha'].is_linked:
        try:
            m.surface_render_method = 'DITHERED'
        except Exception:
            pass
    m.use_backface_culling = False

world = bpy.data.worlds.new("sky"); scn.world = world; world.use_nodes = True
bg = world.node_tree.nodes.get('Background')
bg.inputs[0].default_value = (0.55, 0.7, 0.9, 1.0); bg.inputs[1].default_value = 1.0
sun = bpy.data.lights.new("sun", 'SUN'); sun.energy = 4.0
so = bpy.data.objects.new("sun", sun); scn.collection.objects.link(so)
so.rotation_euler = (math.radians(50), math.radians(10), math.radians(35))

cam_data = bpy.data.cameras.new("cam"); cam = bpy.data.objects.new("cam", cam_data)
scn.collection.objects.link(cam); scn.camera = cam
scn.render.resolution_x, scn.render.resolution_y = 1600, 900
try:
    scn.render.engine = 'BLENDER_EEVEE_NEXT'
except Exception:
    try:
        scn.render.engine = 'BLENDER_EEVEE'
    except Exception:
        scn.render.engine = 'BLENDER_WORKBENCH'
engine = scn.render.engine
if engine == 'BLENDER_WORKBENCH':
    scn.display.shading.color_type = 'TEXTURE'
scn.view_settings.view_transform = 'Standard'


def shoot(name, loc, target, lens):
    cam.location = Vector(loc)
    d = Vector(target) - cam.location
    cam.rotation_euler = d.to_track_quat('-Z', 'Y').to_euler()
    cam_data.lens = lens
    cam_data.clip_end = 3000
    scn.render.filepath = out_prefix + name + ".png"
    bpy.ops.render.render(write_still=True)


shoot("overview", (-210, -330, 230), (-10, 10, 0), 30)
shoot("farm_closeup", (-95, 5, 22), (-62, 52, 3), 30)
shoot("edge_south", (60, -230, 45), (20, -140, 0), 28)
shoot("topdown", (0, 0, 520), (0, 0.01, 0), 28)
print("RENDER_OK", engine)
