#!/usr/bin/env python

# Copyright (c) 2020 Computer Vision Center (CVC) at the Universitat Autonoma de
# Barcelona.
#
# This work is licensed under the terms of the MIT license.
# For a copy, see <https://opensource.org/licenses/MIT>.
"""
Script to integrate CARLA and SUMO simulations
"""

# ==================================================================================================
# -- imports ---------------------------------------------------------------------------------------
# ==================================================================================================

import argparse
import logging
import time
from carla import command


# ==================================================================================================
# -- find carla module ------------------------------------------------------------------------------
# ==================================================================================================

import glob
import os
import sys

try:
    sys.path.append(
        glob.glob('../../PythonAPI/carla/dist/carla-*%d.%d-%s.egg' %
                  (sys.version_info.major, sys.version_info.minor,
                   'win-amd64' if os.name == 'nt' else 'linux-x86_64'))[0])
except IndexError:
    pass

# ==================================================================================================
# -- find traci module ------------------------------------------------------------------------------
# ==================================================================================================

if 'SUMO_HOME' in os.environ:
    sys.path.append(os.path.join(os.environ['SUMO_HOME'], 'tools'))
else:
    sys.exit("please declare environment variable 'SUMO_HOME'")

# ==================================================================================================
# -- sumo integration imports -----------------------------------------------------------------------
# ==================================================================================================

from sumo_integration.bridge_helper import BridgeHelper  # pylint: disable=wrong-import-position
from sumo_integration.carla_simulation import CarlaSimulation  # pylint: disable=wrong-import-position
from sumo_integration.constants import INVALID_ACTOR_ID  # pylint: disable=wrong-import-position
from sumo_integration.sumo_simulation import SumoSimulation  # pylint: disable=wrong-import-position

# ==================================================================================================
# -- synchronization_loop ---------------------------------------------------------------------------
# ==================================================================================================

class SimulationSynchronization(object):
    """
    SimulationSynchronization class is responsible for the synchronization of SUMO and CARLA
    simulations.
    """
    def __init__(self,
                 sumo_simulation,
                 carla_simulation,
                 tls_manager='none',
                 sync_vehicle_color=False,
                 sync_vehicle_lights=False):

        self.sumo = sumo_simulation
        self.carla = carla_simulation

        self.tls_manager = tls_manager
        self.sync_vehicle_color = sync_vehicle_color
        self.sync_vehicle_lights = sync_vehicle_lights
        self.carla_extents = {}

        if tls_manager == 'carla':
            self.sumo.switch_off_traffic_lights()
        elif tls_manager == 'sumo':
            self.carla.switch_off_traffic_lights()

        # Mapped actor ids.
        self.sumo2carla_ids = {}  # Contains only actors controlled by SUMO.
        self.carla2sumo_ids = {}  # Contains only actors controlled by CARLA.

        BridgeHelper.blueprint_library = self.carla.world.get_blueprint_library()
        BridgeHelper.offset = self.sumo.get_net_offset()

        # 配置 vType 到 CARLA 蓝图的映射关系
        self.vtype_to_blueprint = {
            "Aggressive_car": "vehicle.tesla.model3",
            "Conservative_car": "vehicle.tesla.model3",
            "Human_driven_car": "vehicle.tesla.model3"
        }

        # Configuring CARLA simulation in sync mode.
        settings = self.carla.world.get_settings()
        settings.synchronous_mode = True
        settings.fixed_delta_seconds = self.carla.step_length
        self.carla.world.apply_settings(settings)

        traffic_manager = self.carla.client.get_trafficmanager()
        traffic_manager.set_synchronous_mode(True)

    def tick(self):
        """
        Tick to simulation synchronization.
        """
        # -----------------
        # SUMO --> CARLA sync
        # -----------------
        self.sumo.tick()

        # Spawning new SUMO actors in CARLA (i.e., not controlled by CARLA).
        sumo_spawned_actors = self.sumo.spawned_actors - set(self.carla2sumo_ids.values())
        for sumo_actor_id in sumo_spawned_actors:
            self.sumo.subscribe(sumo_actor_id)
            sumo_actor = self.sumo.get_actor(sumo_actor_id)

            # 读取SUMO车辆的vType（假设其保存在属性type_id中）
            vtype = getattr(sumo_actor, "type_id", None)
            if vtype and vtype in self.vtype_to_blueprint:
                blueprint_id = self.vtype_to_blueprint[vtype]
                carla_blueprint = BridgeHelper.blueprint_library.find(blueprint_id)
                # 如果是 Aggressive_car 并且蓝图支持颜色属性，则设置颜色为红色
                if vtype in ["Aggressive_car_type1", "Aggressive_car_type2", "Conservative_car"
                             "Aggressive_car_type3"] and carla_blueprint is not None and carla_blueprint.has_attribute(
                        "color"):
                    carla_blueprint.set_attribute("color", "255,0,0")
                if vtype == "Human_driven_car" and carla_blueprint is not None and carla_blueprint.has_attribute("color"):
                    carla_blueprint.set_attribute("color", "0,0,255")
                if carla_blueprint is None:
                    # 若指定的蓝图未找到，则退回到默认选择方法
                    carla_blueprint = BridgeHelper.get_carla_blueprint(sumo_actor, self.sync_vehicle_color)
            else:
                # 默认蓝图选择方法
                carla_blueprint = BridgeHelper.get_carla_blueprint(sumo_actor, self.sync_vehicle_color)

            if carla_blueprint is not None:
                carla_transform = BridgeHelper.get_carla_transform(sumo_actor.transform,
                                                                   sumo_actor.extent)
                carla_actor_id = self.carla.spawn_actor(carla_blueprint, carla_transform)
                if carla_actor_id != INVALID_ACTOR_ID:
                    self.sumo2carla_ids[sumo_actor_id] = carla_actor_id
                    self.carla_extents[carla_actor_id] = self.carla.get_actor(carla_actor_id).bounding_box.extent
            else:
                self.sumo.unsubscribe(sumo_actor_id)

        # Destroying SUMO arrived actors in CARLA.
        for sumo_actor_id in self.sumo.destroyed_actors:
            if sumo_actor_id in self.sumo2carla_ids:
                self.carla.destroy_actor(self.sumo2carla_ids.pop(sumo_actor_id))

        batch_cmds = []

        for sumo_id, carla_id in self.sumo2carla_ids.items():
            sumo_actor = self.sumo.get_actor(sumo_id)

            carla_transform = BridgeHelper.get_carla_transform(
                sumo_actor.transform,
                sumo_actor.extent
            )

            # 1. 位姿同步
            batch_cmds.append(command.ApplyTransform(carla_id, carla_transform))

            # 2. 车灯同步（如启用）
            if self.sync_vehicle_lights:
                carla_lights = BridgeHelper.get_carla_lights_state(
                    self.carla.get_actor(carla_id).get_light_state(),
                    sumo_actor.signals
                )
                if carla_lights is not None:
                    if hasattr(command, "SetVehicleLightState"):  # ≥0.9.13 支持
                        batch_cmds.append(command.SetVehicleLightState(carla_id, carla_lights))
                    else:  # 更早版本回退
                        self.carla.get_actor(carla_id).set_light_state(carla_lights)

        # 单次 RPC 推送到服务器；do_tick=True 让 CARLA 立即前进一帧
        if batch_cmds:
            self.carla.client.apply_batch_sync(batch_cmds, True)

        # Updates traffic lights in CARLA based on SUMO information.
        if self.tls_manager == 'sumo':
            common_landmarks = self.sumo.traffic_light_ids & self.carla.traffic_light_ids
            for landmark_id in common_landmarks:
                sumo_tl_state = self.sumo.get_traffic_light_state(landmark_id)
                carla_tl_state = BridgeHelper.get_carla_traffic_light_state(sumo_tl_state)
                self.carla.synchronize_traffic_light(landmark_id, carla_tl_state)

        # -----------------
        # CARLA --> SUMO sync
        # -----------------
        self.carla.tick()

        snapshot = self.carla.world.get_snapshot()
        snap_dict = {s.id: s for s in snapshot}  # 本地字典查找 O(1)

        # Spawning new CARLA actors (not controlled by SUMO).
        carla_spawned_actors = self.carla.spawned_actors - set(self.sumo2carla_ids.values())
        for carla_actor_id in carla_spawned_actors:
            carla_actor = self.carla.get_actor(carla_actor_id)
            type_id = BridgeHelper.get_sumo_vtype(carla_actor)
            color = carla_actor.attributes.get('color', None) if self.sync_vehicle_color else None
            if type_id is not None:
                sumo_actor_id = self.sumo.spawn_actor(type_id, color)
                if sumo_actor_id != INVALID_ACTOR_ID:
                    self.carla2sumo_ids[carla_actor_id] = sumo_actor_id
                    self.sumo.subscribe(sumo_actor_id)

        # Destroying required CARLA actors in SUMO.
        for carla_actor_id in self.carla.destroyed_actors:
            if carla_actor_id in self.carla2sumo_ids:
                self.sumo.destroy_actor(self.carla2sumo_ids.pop(carla_actor_id))

        # Updating CARLA actors in SUMO.
        for carla_id, sumo_id in self.carla2sumo_ids.items():
            snap = snap_dict.get(carla_id)
            if snap is None:  # 漏网或已销毁
                continue

            carla_tf = snap.get_transform()  # 本地调用，无 RPC
            extent = self.carla_extents[carla_id]  # 常量缓存

            sumo_tf = BridgeHelper.get_sumo_transform(carla_tf, extent)

            if self.sync_vehicle_lights:
                carla_lights = self.carla.get_actor_light_state(carla_id)  # 仍需一次 RPC
                sumo_lights = BridgeHelper.get_sumo_lights_state(
                    self.sumo.get_actor(sumo_id).signals,
                    carla_lights) if carla_lights else None
            else:
                sumo_lights = None

            self.sumo.synchronize_vehicle(sumo_id, sumo_tf, sumo_lights)

        # Updates traffic lights in SUMO based on CARLA information.
        if self.tls_manager == 'carla':
            common_landmarks = self.sumo.traffic_light_ids & self.carla.traffic_light_ids
            for landmark_id in common_landmarks:
                carla_tl_state = self.carla.get_traffic_light_state(landmark_id)
                sumo_tl_state = BridgeHelper.get_sumo_traffic_light_state(carla_tl_state)
                self.sumo.synchronize_traffic_light(landmark_id, sumo_tl_state)

    def close(self):
        """
        Cleans synchronization.
        """
        # Configuring CARLA simulation in async mode.
        settings = self.carla.world.get_settings()
        settings.synchronous_mode = False
        settings.fixed_delta_seconds = None
        self.carla.world.apply_settings(settings)

        # Destroying synchronized actors.
        for carla_actor_id in self.sumo2carla_ids.values():
            self.carla.destroy_actor(carla_actor_id)
        for sumo_actor_id in self.carla2sumo_ids.values():
            self.sumo.destroy_actor(sumo_actor_id)

        # Closing SUMO and CARLA client.
        self.carla.close()
        self.sumo.close()


def synchronization_loop(args):
    """
    Entry point for SUMO-CARLA co-simulation.
    """
    sumo_simulation = SumoSimulation(args.sumo_cfg_file, args.step_length, args.sumo_host,
                                     args.sumo_port, args.sumo_gui, args.client_order)
    carla_simulation = CarlaSimulation(args.carla_host, args.carla_port, args.step_length)
    synchronization = SimulationSynchronization(sumo_simulation, carla_simulation, args.tls_manager,
                                                args.sync_vehicle_color, args.sync_vehicle_lights)
    try:
        while True:
            start = time.time()
            synchronization.tick()
            end = time.time()
            elapsed = end - start
            if elapsed < args.step_length:
                time.sleep(args.step_length - elapsed)
    except KeyboardInterrupt:
        logging.info('Cancelled by user.')
    finally:
        logging.info('Cleaning synchronization')
        synchronization.close()


if __name__ == '__main__':
    argparser = argparse.ArgumentParser(description=__doc__)
    argparser.add_argument('sumo_cfg_file', type=str, help='SUMO configuration file')
    argparser.add_argument('--carla-host',
                           metavar='H',
                           default='127.0.0.1',
                           help='IP of the CARLA host server (default: 127.0.0.1)')
    argparser.add_argument('--carla-port',
                           metavar='P',
                           default=2000,
                           type=int,
                           help='TCP port to listen to (default: 2000)')
    argparser.add_argument('--sumo-host',
                           metavar='H',
                           default=None,
                           help='IP of the SUMO host server (default: 127.0.0.1)')
    argparser.add_argument('--sumo-port',
                           metavar='P',
                           default=None,
                           type=int,
                           help='TCP port to listen to (default: 8813)')
    argparser.add_argument('--sumo-gui', action='store_true', help='run the GUI version of SUMO')
    argparser.add_argument('--step-length',
                           default=0.03,
                           type=float,
                           help='set fixed delta seconds (default: 0.03s)')
    argparser.add_argument('--client-order',
                           metavar='TRACI_CLIENT_ORDER',
                           default=1,
                           type=int,
                           help='client order number for the co-simulation TraCI connection (default: 1)')
    argparser.add_argument('--sync-vehicle-lights',
                           action='store_true',
                           help='synchronize vehicle lights state (default: False)')
    argparser.add_argument('--sync-vehicle-color',
                           action='store_true',
                           help='synchronize vehicle color (default: False)')
    argparser.add_argument('--sync-vehicle-all',
                           action='store_true',
                           help='synchronize all vehicle properties (default: False)')
    argparser.add_argument('--tls-manager',
                           type=str,
                           choices=['none', 'sumo', 'carla'],
                           help="select traffic light manager (default: none)",
                           default='none')
    argparser.add_argument('--debug', action='store_true', help='enable debug messages')
    arguments = argparser.parse_args()

    if arguments.sync_vehicle_all is True:
        arguments.sync_vehicle_lights = True
        arguments.sync_vehicle_color = True

    if arguments.debug:
        logging.basicConfig(format='%(levelname)s: %(message)s', level=logging.DEBUG)
    else:
        logging.basicConfig(format='%(levelname)s: %(message)s', level=logging.INFO)

    synchronization_loop(arguments)