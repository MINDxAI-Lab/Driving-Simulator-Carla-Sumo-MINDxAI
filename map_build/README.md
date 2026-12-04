# Map build tools

Scripts that turn a RoadRunner scene into a CARLA 0.9.15 map and deploy it into the packaged CARLA (`WindowsNoEditor`) that `experiment_launcher.py` runs. They need CARLA 0.9.15 built from source with CARLA's Unreal Engine 4.26 fork, Visual Studio 2019, the `simulator_3.9` conda environment (CARLA Python API, numpy, scipy, Pillow) and Blender 5.2 (step 2c).

| Folder | Contents | Where it goes |
|---|---|---|
| `carla-0.9.15-src/` | `update_map.bat` and the editor scripts of each step | root of the CARLA source tree |
| `carla-0.9.15-src/Build/Combined_Scene_tools/` | build and checks for very large scenes (Combined_Scene, 82k props) | `<CARLA source>/Build/Combined_Scene_tools/` |
| `town07_to_roadrunner/` | export of CARLA Town07 roads and props into a RoadRunner scene | anywhere, see its README |
| `diagnostics/` | FBX checks used when a cooked map showed deleted roads and doubled assets | standalone Python |

The scripts contain absolute paths of the lab machine. Before using them elsewhere, edit the `set` lines at the top of `update_map.bat` (`SRC`, `UE4_ROOT`, `CONDA_PY`, `TARGET`, `RR_EXPORTS`), the Python path in the `.ps1` files and the Blender path (`BLENDER_EXE`).

## Standard workflow

1. RoadRunner: File > Export > CARLA with the map name (for example `Highway_v2`) into the project's `Exports` folder, or straight into `<CARLA source>/Import/<MapName>/`. The exported `.xodr` must contain `</OpenDRIVE>` exactly once; an old RoadRunner project once wrote corrupted files, and exporting from a new project fixed it.
2. `update_map.bat <MapName>`
3. SUMO net for co-simulation: `python Co-Simulation/Sumo/util/netconvert_carla.py <MapName>.xodr --output <MapName>.net.xml`, then the corridor and the session routes.

| Step | Script | What it does |
|---|---|---|
| 0 | `update_map.bat` | copies a newer `<MapName>.fbx/.xodr/.rrdata.xml/.geojson` from the RoadRunner `Exports` folder into `Import/<MapName>/` |
| 1 | CARLA `Util/BuildTools/Import.py` | imports fbx and xodr as editor assets. The other map folders under `Import/` are moved aside during this step, because `Import.py` merges every folder it finds into the same package |
| 2 | `place_buildings.py` | places every building and prop mesh that the CARLA import left unplaced |
| 2b | `fix_rr_materials.py` | signs, leaves and fences become masked materials that use the texture alpha (UE 4.26 imports them as translucent with the red channel as opacity), leaves become two-sided |
| 2c | `fix_terrain_collision.py`, `subdivide_collision_blender.py` | map-sized meshes with triangles up to about 800 m long get a subdivided copy as complex collision (Blender). Without it cars bounce on the Highway_v2 on-ramp |
| 2d | `optimize_instances.py` | instanced props (`RRInstances_` HISM actors): generated LODs, cull distances by object size, no shadows below 2 m. Maps without such actors are unchanged |
| 3 | `make package` | cooks `Build/UE4Carla/<MapName>_0.9.15-dirty.zip`; the previous zip is kept as `.prev` |
| 4 | `update_map.bat` | extracts the zip into `WindowsNoEditor`; the launcher lists the map automatically |

`update_map.bat <MapName> recook` runs steps 2b to 4 without a new import, `update_map.bat <MapName> deploy` runs step 4 only. `set NO_DEPLOY=1` stops after the cook and `set KEEP_CARLA=1` leaves a running CARLA server alone. `_run_package.bat <MapName>` runs only the cook. Load a custom map with its full path, `/Game/<MapName>/Maps/<MapName>/<MapName>`.

## Very large scenes (Combined_Scene)

`Combined_Scene.fbx` has 82,327 placed objects, and a direct import runs out of memory. The scene was built with the scripts in `Build/Combined_Scene_tools/`, in this order:

1. `compact.py` (reads the RoadRunner export in `<CARLA source>/Combined_Scene/` through `fbx_data.py`) merges repeated placements into 453 prototype meshes. It writes the reduced fbx to `Import/Combined_Scene/`, the placements to `instances.json` and the geometry for pedestrian navigation to `nav_source.fbx`.
2. `nav.py` builds `Combined_Scene.bin` (pedestrian navigation) with a Recast build; `nav_accel.py` patches the Recast sample for speed (`recast_fast/`, `recast_parallel/` hold the patched sources and compiler options).
3. `finish_build.ps1` imports with CARLA's import functions (`import_target.py`), runs `finish_map.py` in the editor (`place_buildings.py`, one HISM actor per prototype, `fix_rr_materials.py`, `fix_terrain_collision.py`; the placement counts are checked against `instances.json`) and cooks. `resume_placed.py` repeats the editor part on an existing import, together with `instanced_materials.py`.
4. `validate_cooked.ps1`, `deploy_check.py` and `verify_runtime.py` check the zip contents and drive on the map in a separate CARLA server (port 2650).
5. `update_map.bat Combined_Scene deploy`.

Do not run `update_map.bat Combined_Scene` without a mode: steps 1 and 2 do not create the HISM actors. Step 2d was added later (2026-12-01) and was applied to the finished level with the editor commandlet (`UE4Editor-Cmd <uproject> -run=pythonscript -script=optimize_instances.py`), followed by `_run_package.bat Combined_Scene` and the deploy mode. It raised the server frame rate from 29-103 to 485-591 FPS.

`perf_and_collision_checks/` holds the frame rate, triangle count and lane collision checks used for that fix; its README lists the commands.
