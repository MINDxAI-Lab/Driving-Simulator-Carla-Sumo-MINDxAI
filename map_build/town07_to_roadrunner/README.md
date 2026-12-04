# CARLA Town07 into RoadRunner

These scripts built a RoadRunner scene from CARLA's Town07: the road network from `Town07.xodr` plus 4128 CARLA objects (1565 pine trees, reeds, hedges, buildings, fences, power lines, street lights, parked cars, terrain tiles and the landscape). The scene, the 125 converted models and 70 textures (about 105 MB) are kept outside the repository, in `aggressive_driving/carla_maps/town07/` on the lab machine and in the RoadRunner project `Experiment_v2_maps/New RoadRunner Project` (`Scenes/Town07.rrscene`, `Assets/Town07/`). The same pipeline works for other CARLA towns.

Everything runs from the command line.

1. `t07_export.py` runs in the CARLA source editor without a window (`UE4Editor-Cmd.exe CarlaUE4.uproject -run=pythonscript`, env `T07_EXPORT_DIR`). It exports one FBX per mesh type, the colour texture of each material (picked from the asset dependencies) and the world transform of every instance. Nothing is saved back into CARLA.
2. `t07_landscape.py` exports the landscape. Actor selection does not work in commandlet mode, so the script removes the other actors in memory and exports the whole level without saving.
3. `t07_build.py prep` converts the textures to PNG (2048 px for buildings, 1024 px for the rest) and writes the Blender job list.
4. `bl_convert.py` runs in Blender without a window. It connects colour and alpha textures, duplicates reversed faces for two-sided materials, keeps only the first UV set, reduces the landscape to 250k faces, cuts terrain tiles that RoadRunner's own ground covers, and writes the FBX files into the RoadRunner project's `Assets/Town07/`.
5. `t07_build.py hdmap` writes every instance as a static object of a RoadRunner HD Map (`.rrhd`) and runs the numeric checks. `hdmap_writer.py` is a minimal writer that does not need the protobuf library; `pbraw.py` reads the format back.
6. RoadRunner API (`AppRoadRunner.exe --projectPath <project> --apiPort 35707`, then `CmdRoadRunnerApi`): NewScene, import the xodr with signals, import the `.rrhd` with `clear_scene_of_existing_data=false`, SaveScene.

`render_preview.py`, `dump_fbx_verts.py`, `rr_surface_tris.py` and `probe_offset.py` render previews and compare vertex positions in RoadRunner exports with the CARLA transforms. The largest position error was 5 mm, and all 4128 instances were placed.

HD Map placement rules (calibrated with an asymmetric test model):

- The file is a varint length prefix, the Header message, then the HDMap message.
- The box centre is the centre of the model's bounding box and `dimension` holds half the side lengths. RoadRunner scales the model to the box first and rotates it afterwards.
- Rotation is R = Rz(heading)·Ry(pitch)·Rx(roll), right-handed, counter-clockwise positive, in radians.
- RoadRunner ignores the projection in the Header. Coordinates must be scene-local; for Town07 the scene offset is (-59.491, 62.328), and RoadRunner adds it back when it exports OpenDRIVE or CARLA files.
- UE centimetres convert to OpenDRIVE metres as x/100, -y/100, z/100.

If RoadRunner is running while the FBX files are rewritten, it keeps the old models and reports "Failed to load asset". Close RoadRunner before regenerating.

Not imported: ground cover (about 240k grass, corn and wheat instances), CARLA's road, kerb and sidewalk meshes (RoadRunner builds its own roads from the xodr), CARLA's stop and yield signs and traffic lights (RoadRunner creates them from the xodr signals) and the sky. Materials keep only colour and alpha, so the scene looks flatter than in CARLA.

To bring an edited scene back into CARLA, save it under a new name (not Town07, which clashes with CARLA's own map), export with File > Export > CARLA and run `update_map.bat <NewName>` (see `../README.md`).
