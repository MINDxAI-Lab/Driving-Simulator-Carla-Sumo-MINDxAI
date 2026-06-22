"""Follow the hero/ego with the CARLA spectator camera.

Usage (any time a hero exists, e.g. during stress tests or experiments):
  python watch_hero.py [seconds]     # default 120
Stop early with Ctrl+C. Read-only apart from moving the spectator.
"""
import sys
import time

import carla


def main():
    duration = float(sys.argv[1]) if len(sys.argv) > 1 else 120.0
    client = carla.Client("127.0.0.1", 2000)
    client.set_timeout(10.0)
    world = client.get_world()
    spectator = world.get_spectator()
    t0 = time.time()
    try:
        while time.time() - t0 < duration:
            heroes = [a for a in world.get_actors().filter("vehicle.*")
                      if a.attributes.get("role_name", "") == "hero"]
            if heroes:
                loc = heroes[0].get_transform().location
                spectator.set_transform(carla.Transform(
                    carla.Location(loc.x - 25, loc.y, loc.z + 18),
                    carla.Rotation(pitch=-25, yaw=0)))
            time.sleep(0.1)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
