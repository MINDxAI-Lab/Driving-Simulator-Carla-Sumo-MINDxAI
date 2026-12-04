Combined_Scene checks (2026-12-01)

fps_probe.py        server FPS in async mode at spawn points, optionally with the
                    experiment camera set (3840x720 + three 640x360 mirrors).
                    python fps_probe.py --map /Game/Combined_Scene/Maps/Combined_Scene/Combined_Scene --spots 0,50,100,200,300 [--cams]
                    (Git Bash: export MSYS_NO_PATHCONV=1 first)
scene_stats.py      editor commandlet; triangle/LOD/cull/shadow inventory of a map
                    (env SCENE_MAP, SCENE_STATS_OUT).
lane_samples.py     with CARLA running: writes lane_samples.json (driving lanes every 5 m).
lane_scan.py        editor commandlet; traces across every lane sample at 0.5/1.0/1.5 m and
                    lists blocking components (env FB_DIR = folder of lane_samples.json, SCAN_OUT).
fix_bike_collision.py  sets NoCollision on Copy_of_Bike_top_level_part_1220_light_Prop, whose
                    broken convex collision blocked 3161 of 10633 lane samples.
client_fps_run.py   runs simulator_main.py for N seconds and reports the client loop rate
                    (run from a scratch folder holding a copy of wheel_config.ini).
snap.py             saves 1280x720 camera images at spawn points.

Editor runs: use UE4Editor-Cmd -run=pythonscript -script=... for commandlets; for a GUI
editor session use -ExecCmds="py <script>" (-ExecutePythonScript closes the editor after
the script returns).
