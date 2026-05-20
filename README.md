## What's New

1. **Experiment Launcher UI** (`experiment_launcher.py`) — a windowed launcher that makes it easy to configure and start the CARLA / SUMO co-simulation with a few clicks: select the map, switch CARLA towns, toggle SUMO GUI, pick the Python environment, set step length / TLS / vehicle sync, choose which SUMO outputs (FCD, tripinfo, summary, vehroute, emission, message log) to record, and watch live stdout/stderr in the built-in console.
2. **Bug fixes** — addressed several known issues, including traffic-light desynchronization in certain scenarios, incorrect vehicle state updates, occasional crashes, and other stability problems.

## How to Use

1. **Start the CARLA server** first (run `CarlaUE4.exe` from your CARLA `WindowsNoEditor` directory, or the launcher / batch script you normally use).
2. **Run `experiment_launcher.py`** to configure the server-side setup and start the SUMO ↔ CARLA co-simulation.
   - Pick the map, options, and SUMO output settings in the UI.
   - Press **Switch Map + Start Co-Simulation** (or use the individual buttons) to load the chosen town in CARLA and bring up co-simulation.
3. **Run `simulator_main.py`** to start the driving simulator client — this connects to the running CARLA server and gives you the driver-side experience (steering wheel input, HUD, mirrors, minimap, logging, etc.).

---

> **MIND x AI Lab, Industrial & Systems Engineering (ISE), University of Louisville**
> Copyright © 2025
>
> This repository develops a realistic driving simulator based on Carla.
>
> **Key Features:**
> 1. Compatible with Logitech series steering wheels/pedals (the default config.ini file is adapted for the Logitech G Pro Racing Wheel and Pedals combo)
> 2. Features advanced driving simulation functions including dashboard, rearview mirror, handbrake, etc. In addition to basic driving simulation for steering, acceleration, and braking.
> 3. Camera system capable for customized driving view (or other surrounding views).
> 4. Minimap and automatic navigation system.
> 5. Driving log recording function.
> 6. Supports Carla-SUMO co-simulation (with optimized synchronization code for high-density traffic).
>
> **Acknowledgements**
>
> **Yan Chen** — Whole system design & maintenance
> **Dr. Yunmei Liu** — Strategic guidance & project review
> This repository is funded and supported by Dr. Yunmei Liu, MIND x AI Lab, and the ISE Department, University of Louisville.
