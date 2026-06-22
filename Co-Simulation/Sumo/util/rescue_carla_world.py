"""Restore the CARLA world after a co-simulation client has ended.

A sync client that crashes or is hard-killed leaves the world in synchronous
mode with nobody ticking it -- after that every new connection times out,
which looks like a blocked port 2000. This script restores asynchronous mode
and removes leftover SUMO-controlled puppet vehicles. The ego vehicle
(role_name hero/ego) is never touched.

The experiment launcher runs this automatically whenever co-simulation
stops; it can also be run by hand:
  python rescue_carla_world.py
"""
import sys

import carla


def main():
    client = carla.Client("127.0.0.1", 2000)
    client.set_timeout(15.0)
    world = client.get_world()

    settings = world.get_settings()
    was_sync = settings.synchronous_mode
    if was_sync:
        settings.synchronous_mode = False
        settings.fixed_delta_seconds = None
        world.apply_settings(settings)

    batch = []
    for actor in world.get_actors().filter("vehicle.*"):
        if actor.attributes.get("role_name", "") in ("hero", "ego", "ego_vehicle"):
            continue
        batch.append(carla.command.DestroyActor(actor.id))
    if batch:
        client.apply_batch_sync(batch, False)

    print("world OK: %s, removed %d leftover NPC vehicles"
          % ("sync mode cleared" if was_sync else "already async", len(batch)))


if __name__ == "__main__":
    try:
        main()
    except RuntimeError as error:
        print("CARLA not reachable (%s) - if this persists, restart CarlaUE4.exe" % error)
        sys.exit(1)
