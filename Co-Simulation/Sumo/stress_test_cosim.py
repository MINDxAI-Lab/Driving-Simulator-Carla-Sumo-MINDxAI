"""Co-simulation stability stress test.

For every session (1-4) this harness runs the REAL co-simulation stack
(run_synchronization + CARLA + SUMO) N times and requires each run to
survive a target simulation time (default 1200 s) without exiting.

Each trial includes a MOVING ego: a kinematic 'hero' vehicle cruising the
eastbound carriageway at ~19 m/s and jumping back to the start at the east
end (like consecutive participant trials). This exercises the production
load profile: bubble materialization following a moving anchor, the ego
twin in SUMO, forced weaves near the ego, and despawn/spawn surges at the
jump-backs. Autopilot is never used (client-side TM crashes on Map_v1).

Outputs:
  stress_results.log              one line per trial + final summary
  stress_logs/sessX_runY.log      combined cosim stdout/stderr
  stress_logs/sessX_runY_python.log   copy of cosim_last_run.log

Usage:
  python stress_test_cosim.py                       # 4 sessions x 5 x 1200 s
  python stress_test_cosim.py --sessions 1 --runs 1 --target 90   # smoke
"""
import argparse
import datetime
import os
import re
import shutil
import signal
import subprocess
import sys
import threading
import time

import carla

SUMO_DIR = os.path.dirname(os.path.abspath(__file__))
MAP_DIR = os.path.join(SUMO_DIR, "util", "net", "Map_v1")
SUMOCFG = os.path.join(MAP_DIR, "Map_v1.sumocfg")
WINDOWS_NO_EDITOR = os.path.abspath(os.path.join(SUMO_DIR, "..", ".."))
CARLA_EXE = os.path.join(WINDOWS_NO_EDITOR, "CarlaUE4.exe")
MAP_NAME = "/Game/Map_v1/Maps/Map_v1/Map_v1"
LOG_DIR = os.path.join(SUMO_DIR, "stress_logs")
RESULTS = os.path.join(SUMO_DIR, "stress_results.log")

EGO_SPEED = 19.0          # m/s along the corridor
PATH_START = carla.Location(x=-1400.0, y=6.0, z=5.0)


def log_line(text):
    stamp = datetime.datetime.now().strftime("%H:%M:%S")
    line = "%s | %s" % (stamp, text)
    print(line, flush=True)
    with open(RESULTS, "a", encoding="utf-8") as f:
        f.write(line + "\n")


def get_world(timeout=6.0):
    client = carla.Client("127.0.0.1", 2000)
    client.set_timeout(timeout)
    return client, client.get_world()


def ensure_server(force_restart=False):
    """Make sure a responsive CARLA with Map_v1 is on port 2000.

    force_restart=True kills any running server first: UE4 accumulates
    GC/fragmentation load under heavy actor churn (realtime factor decayed
    0.92 -> 0.47 over the first 5 back-to-back runs of the 2026-06-11
    suite), so a fresh server per run is the default for meaningful
    stability results."""
    if not force_restart:
        try:
            _, world = get_world()
            if "Map_v1" in world.get_map().name:
                return
            log_line("server has wrong map, reloading Map_v1 ...")
            client = carla.Client("127.0.0.1", 2000)
            client.set_timeout(240.0)
            client.load_world(MAP_NAME)
            time.sleep(8)
            return
        except RuntimeError:
            pass
        log_line("server unresponsive -> restarting CarlaUE4 ...")
    else:
        log_line("starting a fresh CarlaUE4 for this run ...")
    subprocess.run(["taskkill", "/F", "/IM", "CarlaUE4-Win64-Shipping.exe"],
                   capture_output=True)
    subprocess.run(["taskkill", "/F", "/IM", "CarlaUE4.exe"],
                   capture_output=True)
    time.sleep(5)
    subprocess.Popen([CARLA_EXE, "-quality-level=Low"])
    time.sleep(45)
    client = carla.Client("127.0.0.1", 2000)
    client.set_timeout(240.0)
    client.load_world(MAP_NAME)
    time.sleep(10)
    log_line("server restarted with Map_v1")


def clean_world():
    client, world = get_world(timeout=20.0)
    settings = world.get_settings()
    if settings.synchronous_mode:
        settings.synchronous_mode = False
        settings.fixed_delta_seconds = None
        world.apply_settings(settings)
    vehicles = list(world.get_actors().filter("vehicle.*"))
    if vehicles:
        client.apply_batch_sync(
            [carla.command.DestroyActor(v.id) for v in vehicles], False)


def set_session(session):
    text = open(SUMOCFG, encoding="utf-8").read()
    new = re.sub(r'(<route-files\s+value=")[^"]*(")',
                 lambda m: m.group(1) + "Map_v1_id%d.rou.xml" % session + m.group(2),
                 text, count=1)
    open(SUMOCFG, "w", encoding="utf-8").write(new)


def build_path(world):
    """Eastbound lane centerline as a polyline with cumulative distances."""
    wp = world.get_map().get_waypoint(PATH_START)
    pts, dists, total = [], [0.0], 0.0
    while wp is not None and len(pts) < 3000:
        loc, yaw = wp.transform.location, wp.transform.rotation.yaw
        if pts:
            step = loc.distance(carla.Location(*pts[-1][:3]))
            if step < 0.1:
                break
            total += step
            dists.append(total)
        pts.append((loc.x, loc.y, loc.z, yaw))
        if loc.x > 1430.0:
            break
        nxt = wp.next(2.0)
        wp = nxt[0] if nxt else None
    return pts, dists, total


def spawn_hero(world, pts):
    bp = world.get_blueprint_library().find("vehicle.lincoln.mkz_2017")
    bp.set_attribute("role_name", "hero")
    x, y, z, yaw = pts[0]
    tf = carla.Transform(carla.Location(x, y, z + 0.3), carla.Rotation(yaw=yaw))
    hero = world.spawn_actor(bp, tf)
    hero.set_simulate_physics(False)
    return hero


def hero_transform(pts, dists, s):
    import bisect
    i = max(1, min(bisect.bisect_left(dists, s), len(pts) - 1))
    f = (s - dists[i - 1]) / max(1e-6, dists[i] - dists[i - 1])
    ax, ay, az, ayaw = pts[i - 1]
    bx, by, bz, byaw = pts[i]
    return carla.Transform(
        carla.Location(ax + (bx - ax) * f, ay + (by - ay) * f,
                       az + (bz - az) * f + 0.3),
        carla.Rotation(yaw=byaw))


class OutputReader(threading.Thread):
    """Tail the co-simulation's output; track heartbeat sim time."""

    def __init__(self, proc, path):
        super().__init__(daemon=True)
        self.proc, self.path = proc, path
        self.sim_time = 0.0
        self.rpc_warnings = 0

    def run(self):
        with open(self.path, "w", encoding="utf-8", errors="replace") as f:
            for line in self.proc.stdout:
                f.write(line)
                m = re.search(r"heartbeat: sim time (\d+)", line)
                if m:
                    self.sim_time = float(m.group(1))
                if "RPC error" in line:
                    self.rpc_warnings += 1


def run_trial(session, run_idx, target, wall_cap, fresh_server=True):
    ensure_server(force_restart=fresh_server)
    clean_world()
    _, world = get_world(timeout=20.0)
    pts, dists, total = build_path(world)
    if total < 1000:
        return ("FAIL", 0.0, 0.0, "ego path too short (%.0f m)" % total)
    hero = spawn_hero(world, pts)

    out_path = os.path.join(LOG_DIR, "sess%d_run%d.log" % (session, run_idx))
    proc = subprocess.Popen(
        [sys.executable, "-u", "run_synchronization.py",
         os.path.join("util", "net", "Map_v1", "Map_v1.sumocfg"),
         "--step-length", "0.03", "--tls-manager", "none",
         "--sumo-no-step-log"],
        cwd=SUMO_DIR, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
        text=True, bufsize=1,
        creationflags=getattr(subprocess, "CREATE_NEW_PROCESS_GROUP", 0))
    reader = OutputReader(proc, out_path)
    reader.start()

    t0 = time.time()
    s = 0.0
    last = t0
    result, note = None, ""
    try:
        while result is None:
            time.sleep(0.05)
            now = time.time()
            s += EGO_SPEED * (now - last)
            last = now
            if s >= total:
                s = 0.0   # jump back to the start = next participant trial
            try:
                hero.set_transform(hero_transform(pts, dists, s))
            except RuntimeError:
                pass      # transient server stall; the cosim watchdog decides
            if proc.poll() is not None:
                result = "FAIL"
                note = "cosim exited early (returncode %s)" % proc.returncode
            elif reader.sim_time >= target:
                result = "PASS"
            elif now - t0 > wall_cap:
                result = "FAIL"
                note = "wall cap %.0fs hit at sim %.0fs (too slow/hung)" % (
                    wall_cap, reader.sim_time)
    finally:
        if proc.poll() is None:
            try:
                proc.send_signal(signal.CTRL_BREAK_EVENT)
                proc.wait(timeout=25)
            except Exception:
                proc.kill()
        try:
            hero.destroy()
        except Exception:
            pass
        try:
            clean_world()
        except Exception:
            pass
        src = os.path.join(SUMO_DIR, "cosim_last_run.log")
        if os.path.exists(src):
            shutil.copy(src, os.path.join(
                LOG_DIR, "sess%d_run%d_python.log" % (session, run_idx)))
        fault = os.path.join(SUMO_DIR, "cosim_fault.log")
        if os.path.exists(fault) and os.path.getsize(fault) > 0:
            shutil.copy(fault, os.path.join(
                LOG_DIR, "sess%d_run%d_fault.log" % (session, run_idx)))
    wall = time.time() - t0
    if reader.rpc_warnings:
        note = (note + "; " if note else "") + \
            "rpc warnings=%d" % reader.rpc_warnings
    return (result, reader.sim_time, wall, note)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--sessions", default="1,2,3,4")
    ap.add_argument("--runs", type=int, default=5)
    ap.add_argument("--target", type=float, default=1200.0)
    ap.add_argument("--wall-cap", type=float, default=1800.0)
    ap.add_argument("--reuse-server", action="store_true",
                    help="keep one CARLA instance across runs (default is a "
                         "fresh server per run; reusing makes later runs "
                         "inherit UE4 performance decay)")
    a = ap.parse_args()

    os.makedirs(LOG_DIR, exist_ok=True)
    sessions = [int(x) for x in a.sessions.split(",")]
    log_line("=== stress suite start: sessions %s x %d runs, target %.0f s ==="
             % (sessions, a.runs, a.target))
    tally = {}
    for session in sessions:
        set_session(session)
        for run_idx in range(1, a.runs + 1):
            log_line("session %d run %d/%d starting ..." %
                     (session, run_idx, a.runs))
            result, sim_t, wall, note = run_trial(
                session, run_idx, a.target, a.wall_cap,
                fresh_server=not a.reuse_server)
            tally.setdefault(session, []).append(result)
            log_line("session %d run %d | %s | sim %.0fs | wall %.0fs | %s" %
                     (session, run_idx, result, sim_t, wall, note or "-"))
            time.sleep(5)
    log_line("=== SUMMARY ===")
    for session in sessions:
        results = tally.get(session, [])
        log_line("session %d: %d/%d PASS  %s" %
                 (session, results.count("PASS"), len(results), results))


if __name__ == "__main__":
    main()
