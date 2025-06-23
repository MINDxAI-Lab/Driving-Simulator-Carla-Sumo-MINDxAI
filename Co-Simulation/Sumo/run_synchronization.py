#!/usr/bin/env python

# Copyright (c) 2025, MIND x AI Lab, University of Louisville
# Licensed under the MIND x AI LAB INTERNAL RESEARCH RESOURCE LICENSE 1.0 (see LICENSE file for details).
# Author(s): Yan Chen <yan.chen.1@louisville.edu>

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
        self.vtype2bp = {
            "Aggressive_car_type1": "vehicle.tesla.model3",
            "Aggressive_car_type2": "vehicle.tesla.model3",
            "Aggressive_car_type3": "vehicle.tesla.model3",
            "Conservative_car": "vehicle.tesla.model3",
            "Human_driven_car": "vehicle.tesla.model3",
        }

        self.vtype2color = {
            "Human_driven_car": "0,0,255",  # 蓝   (R,G,B)
            # 其它 vType → 红
            "Aggressive_car_type1": "255,0,0",
            "Aggressive_car_type2": "255,0,0",
            "Aggressive_car_type3": "255,0,0",
            "Conservative_car": "255,0,0",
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
        单帧同步：SUMO ➜ CARLA ➜ (批量指令+推进) ➜ CARLA ➜ SUMO
        """

        # ============================================================================
        # 1) SUMO 先前进一步，更新其内部状态
        # ============================================================================
        self.sumo.tick()

        for actor in self.carla.world.get_actors().filter('vehicle.*'):

            # 跳过已经映射为 “SUMO→CARLA” 的车辆
            if actor.id in self.sumo2carla_ids.values():
                continue

            # 仅把 “CARLA 自己生成、尚未映射到 SUMO” 的车辆塞进去一次
            if actor.id not in self.carla.spawned_actors and actor.id not in self.carla2sumo_ids:
                self.carla.spawned_actors.add(actor.id)

        # --------------------------------------------------------------------------
        # 1-a 处理 SUMO 端新生成 / 已到达车辆（CARLA 侧的生成与销毁）
        # --------------------------------------------------------------------------
        # ① 新车：SUMO → CARLA
        sumo_spawned = self.sumo.spawned_actors - set(self.carla2sumo_ids.values())
        for sumo_id in sumo_spawned:
            self.sumo.subscribe(sumo_id)
            s_actor = self.sumo.get_actor(sumo_id)

            vtype_id = s_actor.type_id  # like "Human_driven_car"
            bp_name = self.vtype2bp.get(vtype_id, "vehicle.tesla.model3")
            bp = BridgeHelper.blueprint_library.find(bp_name)

            if bp is None:
                continue

            # ---- 手动设置颜色 -----------------------------------------
            color_rgb = self.vtype2color.get(vtype_id, "255,0,0")
            if bp.has_attribute("color"):
                bp.set_attribute("color", color_rgb)

            tf = BridgeHelper.get_carla_transform(s_actor.transform, s_actor.extent)
            carla_id = self.carla.spawn_actor(bp, tf)

            if carla_id != INVALID_ACTOR_ID:
                self.sumo2carla_ids[sumo_id] = carla_id
                self.carla_extents[carla_id] = self.carla.get_actor(carla_id).bounding_box.extent

        # ② 已到站：销毁 CARLA 车辆
        for sumo_id in self.sumo.destroyed_actors:
            carla_id = self.sumo2carla_ids.pop(sumo_id, None)
            if carla_id:
                self.carla.destroy_actor(carla_id)
                self.carla_extents.pop(carla_id, None)

        # --------------------------------------------------------------------------
        # 1-b 构建批量指令 (Transform + 可选灯光)
        # --------------------------------------------------------------------------
        batch = []
        for sumo_id, carla_id in self.sumo2carla_ids.items():
            s_actor = self.sumo.get_actor(sumo_id)

            tf = BridgeHelper.get_carla_transform(s_actor.transform, s_actor.extent)
            batch.append(command.ApplyTransform(carla_id, tf))

            if self.sync_vehicle_lights and hasattr(command, "SetVehicleLightState"):
                lights = BridgeHelper.get_carla_lights_state(0, s_actor.signals)
                batch.append(command.SetVehicleLightState(carla_id, lights))

        # ============================================================================
        # 2) 发送批量指令；do_tick=True → 推进 CARLA 世界一帧
        # ============================================================================
        if batch:
            self.carla.client.apply_batch_sync(batch, True)
        else:
            # 没有车辆需要更新时仍需保持同步
            self.carla.world.tick()

        # ============================================================================
        # 3) 获取本帧快照，用于 CARLA ➜ SUMO 更新
        # ============================================================================
        snapshot = self.carla.world.get_snapshot()
        snap_table = {s.id: s for s in snapshot}

        # --------------------------------------------------------------------------
        # 3-a 处理 CARLA 端新生成 / 已销毁车辆（SUMO 侧的生成与销毁）
        # --------------------------------------------------------------------------
        carla_spawned = self.carla.spawned_actors - set(self.carla2sumo_ids.keys())
        for carla_id in carla_spawned:
            c_actor = self.carla.get_actor(carla_id)
            vtype = BridgeHelper.get_sumo_vtype(c_actor)
            if vtype is None:
                continue
            color = c_actor.attributes.get("color") if self.sync_vehicle_color else None
            sumo_id = self.sumo.spawn_actor(vtype, color)
            if sumo_id != INVALID_ACTOR_ID:
                self.carla2sumo_ids[carla_id] = sumo_id
                self.sumo.subscribe(sumo_id)

                self.carla_extents[carla_id] = c_actor.bounding_box.extent

        for carla_id in self.carla.destroyed_actors:
            sumo_id = self.carla2sumo_ids.pop(carla_id, None)
            if sumo_id:
                self.sumo.destroy_actor(sumo_id)

        # --------------------------------------------------------------------------
        # 3-b 更新 CARLA 车辆在 SUMO 中的位置
        # --------------------------------------------------------------------------
        for carla_id, sumo_id in self.carla2sumo_ids.items():
            snap = snap_table.get(carla_id)
            if snap is None:
                continue  # CARLA 端已消失，等下一循环清理

            sumo_tf = BridgeHelper.get_sumo_transform(
                snap.get_transform(),
                self.carla_extents[carla_id])

            self.sumo.synchronize_vehicle(sumo_id, sumo_tf, None)

        # --------------------------------------------------------------------------
        # 3-c 交通灯同步（可选）
        # --------------------------------------------------------------------------
        if self.tls_manager == "sumo":
            for lid in self.sumo.traffic_light_ids & self.carla.traffic_light_ids:
                state = self.sumo.get_traffic_light_state(lid)
                self.carla.synchronize_traffic_light(
                    lid, BridgeHelper.get_carla_traffic_light_state(state))

        elif self.tls_manager == "carla":
            for lid in self.sumo.traffic_light_ids & self.carla.traffic_light_ids:
                state = self.carla.get_traffic_light_state(lid)
                self.sumo.synchronize_traffic_light(
                    lid, BridgeHelper.get_sumo_traffic_light_state(state))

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