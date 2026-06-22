#!/usr/bin/env python

# Copyright (c) 2019 Intel Labs
#
# This work is licensed under the terms of the MIT license.
# For a copy, see <https://opensource.org/licenses/MIT>.

# Allows controlling a vehicle with a keyboard. For a simpler and more
# documented example, please take a look at tutorial.py.


from __future__ import print_function


# ==============================================================================
# -- find carla module ---------------------------------------------------------
# ==============================================================================


import glob
import json
import os
import sys
from pathlib import Path

try:
    sys.path.append(glob.glob('../carla/dist/carla-*%d.%d-%s.egg' % (
        sys.version_info.major,
        sys.version_info.minor,
        'win-amd64' if os.name == 'nt' else 'linux-x86_64'))[0])
except IndexError:
    pass

PROJECT_DIR = Path(__file__).resolve().parent
ROUTE_CONFIG_PATH = PROJECT_DIR / "route_config.json"


# ==============================================================================
# -- imports -------------------------------------------------------------------
# ==============================================================================


import carla

from carla import ColorConverter as cc

import argparse
import collections
import datetime
import logging
import math
import random
import re
import time
import weakref
import traci
import threading
import queue
from minimap import Minimap, MinimapSprite
from dualcontrol import DualControl
from simple_hud import HUD
from sensors import CollisionSensor, LaneInvasionSensor, GnssSensor
from camera_manager import CameraManager


if sys.version_info >= (3, 0):

    from configparser import ConfigParser

else:

    from ConfigParser import RawConfigParser as ConfigParser

try:
    import pygame

except ImportError:
    raise RuntimeError('cannot import pygame, make sure pygame package is installed')

try:
    import numpy as np
except ImportError:
    raise RuntimeError('cannot import numpy, make sure numpy package is installed')


# ==============================================================================
# -- Global functions ----------------------------------------------------------
# ==============================================================================


def find_weather_presets():
    rgx = re.compile('.+?(?:(?<=[a-z])(?=[A-Z])|(?<=[A-Z])(?=[A-Z][a-z])|$)')
    name = lambda x: ' '.join(m.group(0) for m in rgx.finditer(x))
    presets = [x for x in dir(carla.WeatherParameters) if re.match('[A-Z].+', x)]
    return [(getattr(carla.WeatherParameters, x), name(x)) for x in presets]


def get_actor_display_name(actor, truncate=250):
    name = ' '.join(actor.type_id.replace('_', '.').title().split('.')[1:])
    return (name[:truncate - 1] + u'\u2026') if len(name) > truncate else name


def choose_minimap_destination(world, preferred_location, max_projection_distance=5.0):
    carla_map = world.world.get_map()
    preferred_waypoint = carla_map.get_waypoint(preferred_location)
    if preferred_waypoint is not None:
        projected_location = preferred_waypoint.transform.location
        if projected_location.distance(preferred_location) <= max_projection_distance:
            return projected_location

    spawn_points = carla_map.get_spawn_points()
    if spawn_points:
        player_location = world.player.get_location()
        farthest_spawn = max(
            spawn_points,
            key=lambda transform: transform.location.distance(player_location)
        )
        return farthest_spawn.location

    return preferred_location


# ==============================================================================
# -- World ---------------------------------------------------------------------
# ==============================================================================


def _load_route_config(carla_map_name):
    """Read route_config.json from the project root.

    Returns None if missing/malformed. Skips (returns None) if the configured
    ``map`` doesn't match the CARLA map currently loaded — keeps the launcher's
    route from accidentally being applied to a different town.
    """
    if not ROUTE_CONFIG_PATH.exists():
        return None
    try:
        cfg = json.loads(ROUTE_CONFIG_PATH.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        print(f"[route_config] Failed to read {ROUTE_CONFIG_PATH}: {exc}")
        return None
    configured = cfg.get("map")
    base = (carla_map_name or "").split("/")[-1]
    if configured and base and configured != base:
        print(f"[route_config] Ignoring route — configured for {configured}, "
              f"current map is {base}.")
        return None
    return cfg


class World(object):
    def __init__(self, carla_world, hud, actor_filter, route_config=None):
        self.world = carla_world
        self.hud = hud
        self.player = None
        self.collision_sensor = None
        self.lane_invasion_sensor = None
        self.gnss_sensor = None
        self.camera_manager = None
        self._weather_presets = find_weather_presets()
        self._weather_index = 0
        self._actor_filter = actor_filter
        self.route_config = route_config
        self.restart()
        self.world.on_tick(hud.on_world_tick)

    def _try_spawn_vehicle(self, blueprint, preferred_transform=None, preferred_index=95):
        if preferred_transform is not None:
            actor = self.world.try_spawn_actor(blueprint, preferred_transform)
            if actor is not None:
                return actor

        spawn_points = self.world.get_map().get_spawn_points()
        if not spawn_points:
            return self.world.try_spawn_actor(blueprint, carla.Transform())

        candidates = []
        if 0 <= preferred_index < len(spawn_points):
            candidates.append(spawn_points[preferred_index])

        other_spawn_points = [
            spawn_point
            for index, spawn_point in enumerate(spawn_points)
            if index != preferred_index
        ]
        random.shuffle(other_spawn_points)
        candidates.extend(other_spawn_points)

        for _ in range(3):
            for spawn_point in candidates:
                actor = self.world.try_spawn_actor(blueprint, spawn_point)
                if actor is not None:
                    return actor
            time.sleep(0.05)

        return None

    def restart(self):
        # Keep same camera config if the camera manager exists.
        cam_index = self.camera_manager.index if self.camera_manager is not None else 0
        cam_pos_index = self.camera_manager.transform_index if self.camera_manager is not None else 1
        # Get a random blueprint.
        blueprint = random.choice(self.world.get_blueprint_library().filter(self._actor_filter))
        blueprint.set_attribute('role_name', 'hero')
        if blueprint.has_attribute('color'):
            color = random.choice(blueprint.get_attribute('color').recommended_values)
            blueprint.set_attribute('color', color)

        blueprint_library = self.world.get_blueprint_library()
        ego = blueprint_library.find('vehicle.tesla.model3')
        # set identification for ego
        ego.set_attribute('role_name', 'hero')

        if ego.has_attribute('color'):
            # set color
            ego.set_attribute('color', '0,0,0')  # black
        preferred_spawn = None
        if self.player is not None:
            preferred_spawn = self.player.get_transform()
            preferred_spawn.location.z += 2.0
            preferred_spawn.rotation.roll = 0.0
            preferred_spawn.rotation.pitch = 0.0
            self.destroy()
        elif self.route_config and "spawn" in self.route_config:
            sp = self.route_config["spawn"]
            preferred_spawn = carla.Transform(
                carla.Location(x=float(sp["x"]),
                               y=float(sp["y"]),
                               z=float(sp.get("z", 0.5))),
                carla.Rotation(yaw=float(sp.get("yaw", 0.0))),
            )

        self.player = self._try_spawn_vehicle(ego, preferred_spawn)
        if self.player is None:
            raise RuntimeError("Unable to spawn ego vehicle. Check whether spawn points are occupied.")

        # Set up the sensors.
        self.collision_sensor = CollisionSensor(self.player, self.hud)
        self.lane_invasion_sensor = LaneInvasionSensor(self.player, self.hud)
        self.gnss_sensor = GnssSensor(self.player)
        self.camera_manager = CameraManager(self.player, self.hud)
        self.camera_manager.transform_index = cam_pos_index
        self.camera_manager.set_sensor(cam_index, notify=False)
        actor_type = get_actor_display_name(self.player)
        self.hud.notification(actor_type)

        # traci.vehicle.add("ego", routeID="route0")

    def switch_vehicle_model(self):
        blueprint_library = self.world.get_blueprint_library()
        ego = blueprint_library.find('vehicle.tesla.model3')
        # keep the hero identity and color on respawn (the co-simulation's
        # aggression bubble anchors on role_name == 'hero')
        ego.set_attribute('role_name', 'hero')
        if ego.has_attribute('color'):
            ego.set_attribute('color', '0,0,0')  # black
        # get present info
        spawn_point = self.player.get_transform()
        spawn_point.location.z += 2.0
        spawn_point.rotation.roll = 0.0
        spawn_point.rotation.pitch = 0.0

        # destroy present vehicle
        self.destroy()

        # choose ego vehicle model
        vehicle_blueprint = random.choice(blueprint_library.filter('vehicle.*'))
        print(f"changed to vehicle model: {vehicle_blueprint.id}")

        # spawn
        self.player = self.world.try_spawn_actor(ego, spawn_point)

        # alternative spawn point
        if self.player is None:
            self.player = self._try_spawn_vehicle(vehicle_blueprint)
        if self.player is None:
            raise RuntimeError("Unable to spawn replacement ego vehicle. Check whether spawn points are occupied.")

        # reset camera
        self.collision_sensor = CollisionSensor(self.player, self.hud)
        self.lane_invasion_sensor = LaneInvasionSensor(self.player, self.hud)
        self.gnss_sensor = GnssSensor(self.player)
        self.camera_manager = CameraManager(self.player, self.hud)

        self.camera_manager.set_sensor(0, notify=False)

        # reset HUD
        actor_type = get_actor_display_name(self.player)
        self.hud.notification(actor_type)
    def next_weather(self, reverse=False):
        self._weather_index += -1 if reverse else 1
        self._weather_index %= len(self._weather_presets)
        preset = self._weather_presets[self._weather_index]
        self.hud.notification('Weather: %s' % preset[1])
        self.player.get_world().set_weather(preset[0])

    def tick(self, clock):
        self.hud.tick(self, clock)

    def render(self, display):
        self.camera_manager.render(display)
        self.hud.render(display)


    def destroy(self):
        sensors = [
            self.camera_manager.sensor,
            self.collision_sensor.sensor,
            self.lane_invasion_sensor.sensor,
            self.gnss_sensor.sensor]
        for sensor in sensors:
            if sensor is not None:
                sensor.stop()
                sensor.destroy()
        if self.player is not None:
            player = self.player
            self.player = None
            player.destroy()


# ==============================================================================
# -- Log -----------------------------------------------------------------------
# ==============================================================================
class DrivingDataLogger:
    """
    This is the log that save the driving information in the CSV file
    """
    def __init__(self, filename_prefix="driving_log", log_dir="./log"):
        if not os.path.exists(log_dir):
            os.makedirs(log_dir)

        current_time = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
        self.filename = os.path.join(log_dir, f"{filename_prefix}_{current_time}.csv")
        # generate csv file name with all new fields
        with open(self.filename, 'w') as f:
            f.write("Time,frame_number,simulation_time,speed_mph,long_acc_mps2,lat_acc_mps2,throttle,"
                    "steer,brake,gear,location_x,location_y,lane_invasion,collision,lane_id,"
                    "angular_velocity,distance_traveled,latitude,longitude,"
                    "last_collision_actor,last_collision_impulse,"
                    "last_lane_invasion_type,last_lane_invasion_color,"
                    "front_vehicle_id,headway_distance,headway_time,lead_velocity,"
                    "distance_to_left_edge,distance_to_right_edge,road_id,reverse\n")

    def log(self, time, frame_number, simulation_time, speed_mph, long_acc_mps2, lat_acc_mps2, throttle, steer, brake, gear,
            location_x, location_y, lane_invasion, collision, lane_id,
            angular_velocity, distance_traveled, latitude, longitude,
            last_collision_actor, last_collision_impulse,
            last_lane_invasion_type, last_lane_invasion_color,
            front_vehicle_id, headway_distance, headway_time, lead_velocity,
            distance_to_left_edge, distance_to_right_edge, road_id, reverse):
        """writing data into the csv file with all new fields"""
        with open(self.filename, 'a') as f:
            line = (f"{time},{frame_number},{simulation_time:.2f},{speed_mph:.2f},{long_acc_mps2:.2f},{lat_acc_mps2:.2f},"
                    f"{throttle:.2f},{steer:.2f},{brake:.2f},{gear:.2f},{location_x:.2f},{location_y:.2f},"
                    f"{lane_invasion},{collision},{lane_id},"
                    f"{angular_velocity:.4f},{distance_traveled:.2f},{latitude:.8f},{longitude:.8f},"
                    f"{last_collision_actor},{last_collision_impulse},"
                    f"{last_lane_invasion_type},{last_lane_invasion_color},"
                    f"{front_vehicle_id},{headway_distance:.2f},{headway_time:.2f},{lead_velocity:.2f},"
                    f"{distance_to_left_edge:.2f},{distance_to_right_edge:.2f},{road_id},{reverse}\n")
            f.write(line)



# ==============================================================================
# -- game_loop() ---------------------------------------------------------------
# ==============================================================================


def game_loop(args):
    pygame.init()
    pygame.font.init()
    world = None

    try:
        client = carla.Client(args.host, args.port)
        client.set_timeout(2.0)

        display = pygame.display.set_mode(
            (args.width, args.height),
            pygame.HWSURFACE | pygame.DOUBLEBUF)

        # 在这里创建 logger 实例
        logger = DrivingDataLogger("driving_log")

        # 将 logger 传递给 HUD
        hud = HUD(args.width, args.height, logger=logger)

        # Optional per-run overrides written by experiment_launcher's route editor.
        carla_world = client.get_world()
        route_config = _load_route_config(carla_world.get_map().name)
        world = World(carla_world, hud, args.filter, route_config=route_config)

        minimap = Minimap(world)
        minimap_sprite = MinimapSprite(minimap, world.player)

        all_sprites = pygame.sprite.LayeredUpdates()
        all_sprites.add(minimap_sprite, layer=10)

        # 创建一个 LayeredUpdates 组，并将小地图精灵添加进去，层级设为最高（例如层级 10）
        all_sprites = pygame.sprite.LayeredUpdates()
        all_sprites.add(minimap_sprite, layer=10)

        # Destination + intermediate waypoints come from route_config if present;
        # otherwise fall back to the historical Town06 finish line.
        if route_config and "destination" in route_config:
            d = route_config["destination"]
            preferred_destination = carla.Location(x=float(d["x"]),
                                                   y=float(d["y"]),
                                                   z=float(d.get("z", 0.0)))
        else:
            preferred_destination = carla.Location(x=-50, y=245.0, z=0.0)
        destination = choose_minimap_destination(world, preferred_destination)

        waypoint_locs = []
        if route_config:
            for w in route_config.get("waypoints", []):
                waypoint_locs.append(carla.Location(x=float(w["x"]),
                                                    y=float(w["y"]),
                                                    z=float(w.get("z", 0.0))))
        try:
            if waypoint_locs:
                minimap.set_route(destination, waypoint_locs)
            else:
                minimap.set_destination(destination)
        except Exception as exc:
            logging.warning("minimap route disabled: %s", exc)

        controller = DualControl(world, args.autopilot)

        clock = pygame.time.Clock()

        while True:
            clock.tick_busy_loop(30)
            if controller.parse_events(world, clock):
                return
            world.tick(clock)

            # 清空屏幕（如果需要的话）
            display.fill((0, 0, 0))

            # 绘制世界、HUD等
            world.render(display)
            hud.render(display)

            # 更新小地图精灵
            minimap_sprite.player = world.player
            all_sprites.update()
            all_sprites.draw(display)

            # 最后只刷新一次屏幕
            pygame.display.flip()

    finally:

            if world is not None:
                world.destroy()

            pygame.quit()


# ==============================================================================
# -- main() --------------------------------------------------------------------
# ==============================================================================


def main():
    argparser = argparse.ArgumentParser(
        description='CARLA Manual Control Client')
    argparser.add_argument(
        '-v', '--verbose',
        action='store_true',
        dest='debug',
        help='print debug information')
    argparser.add_argument(
        '--host',
        metavar='H',
        default='127.0.0.1',
        help='IP of the host server (default: 127.0.0.1)')
    argparser.add_argument(
        '-p', '--port',
        metavar='P',
        default=2000,
        type=int,
        help='TCP port to listen to (default: 2000)')
    argparser.add_argument(
        '-a', '--autopilot',
        action='store_true',
        help='enable autopilot')
    argparser.add_argument(
        '--res',
        metavar='WIDTHxHEIGHT',
        default='3840x720',
        help='window resolution (default: 2560x1440')
    argparser.add_argument(
        '--filter',
        metavar='PATTERN',
        default='vehicle.*',
        help='actor filter (default: "vehicle.*")')
    args = argparser.parse_args()

    args.width, args.height = [int(x) for x in args.res.split('x')]

    log_level = logging.DEBUG if args.debug else logging.INFO
    logging.basicConfig(format='%(levelname)s: %(message)s', level=log_level)

    logging.info('listening to server %s:%s', args.host, args.port)

    print(__doc__)

    try:

        game_loop(args)

    except KeyboardInterrupt:
        print('\nCancelled by user. Bye!')


if __name__ == '__main__':

    main()
