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

import carla
from carla import command

# ==================================================================================================
# -- find traci module ------------------------------------------------------------------------------
# ==================================================================================================

if 'SUMO_HOME' in os.environ:
    sys.path.append(os.path.join(os.environ['SUMO_HOME'], 'tools'))
else:
    sys.exit("please declare environment variable 'SUMO_HOME'")

import traci  # pylint: disable=wrong-import-position

# ==================================================================================================
# -- sumo integration imports -----------------------------------------------------------------------
# ==================================================================================================

from sumo_integration.bridge_helper import BridgeHelper  # pylint: disable=wrong-import-position
from sumo_integration.carla_simulation import CarlaSimulation  # pylint: disable=wrong-import-position
from sumo_integration.constants import INVALID_ACTOR_ID  # pylint: disable=wrong-import-position
from sumo_integration.sumo_simulation import SumoSimulation, SumoVehSignal  # pylint: disable=wrong-import-position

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
        self._sumo_previous_light_signals = {}

        if tls_manager == 'carla':
            self.sumo.switch_off_traffic_lights()
        elif tls_manager == 'sumo':
            self.carla.switch_off_traffic_lights()

        # Mapped actor ids.
        self.sumo2carla_ids = {}  # Contains only actors controlled by SUMO.
        self.carla2sumo_ids = {}  # Contains only actors controlled by CARLA.

        BridgeHelper.blueprint_library = self.carla.world.get_blueprint_library()
        BridgeHelper.offset = self.sumo.get_net_offset()

        # 閰嶇疆 vType 鍒?CARLA 钃濆浘鐨勬槧灏勫叧绯?
        self.vtype2bp = {
            "Aggressive_car_type1": "vehicle.tesla.model3",
            "Aggressive_car_type2": "vehicle.tesla.model3",
            "Aggressive_car_type3": "vehicle.tesla.model3",
            "Conservative_car": "vehicle.tesla.model3",
            "Human_driven_car": "vehicle.tesla.model3",
        }

        self.vtype2color = {
            "Human_driven_car": "0,0,255",  # 钃?  (R,G,B)
            # 鍏跺畠 vType 鈫?绾?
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

    def _compose_carla_lights(self, sumo_id, carla_id, sumo_actor):
        """
        Build CARLA vehicle light state directly from SUMO TraCI vehicle signals.
        """
        sumo_lights = sumo_actor.signals or 0
        previous_signals = self._sumo_previous_light_signals.get(sumo_id)
        if sumo_lights != previous_signals:
            logging.debug(
                'SUMO vehicle %s signals=%s (%s)',
                sumo_id,
                sumo_lights,
                self._describe_sumo_signals(sumo_lights))
            self._sumo_previous_light_signals[sumo_id] = sumo_lights

        current_carla_lights = self.carla.get_actor_light_state(carla_id)
        if current_carla_lights is None:
            current_carla_lights = 0

        return BridgeHelper.get_carla_lights_state(current_carla_lights, sumo_lights)

    @staticmethod
    def _describe_sumo_signals(signals):
        names = []
        for name in dir(SumoVehSignal):
            if name.startswith('_'):
                continue
            value = getattr(SumoVehSignal, name)
            if isinstance(value, int) and signals & value:
                names.append(name)
        return '|'.join(names) if names else 'none'

    @staticmethod
    def _as_carla_light_state(lights):
        if isinstance(lights, carla.VehicleLightState):
            return lights
        return carla.VehicleLightState(lights)

    def _destroy_sumo_actor_for_carla_actor(self, carla_id, reason):
        """
        Remove the SUMO-side mirror of a CARLA-controlled actor.
        """
        sumo_id = self.carla2sumo_ids.pop(carla_id, None)
        self.carla_extents.pop(carla_id, None)
        self.carla.spawned_actors.discard(carla_id)
        self.carla.destroyed_actors.discard(carla_id)

        if sumo_id is None:
            return

        try:
            self.sumo.destroy_actor(sumo_id)
            logging.info(
                'Removed SUMO actor %s because CARLA actor %s disappeared (%s).',
                sumo_id,
                carla_id,
                reason)
        except traci.exceptions.TraCIException as error:
            logging.debug(
                'SUMO actor %s for CARLA actor %s was already gone while removing it: %s',
                sumo_id,
                carla_id,
                error)

    def tick(self):
        """
        鍗曞抚鍚屾锛歋UMO 鉃?CARLA 鉃?(鎵归噺鎸囦护+鎺ㄨ繘) 鉃?CARLA 鉃?SUMO
        """

        # ============================================================================
        # 1) SUMO 鍏堝墠杩涗竴姝ワ紝鏇存柊鍏跺唴閮ㄧ姸鎬?
        # ============================================================================
        self.sumo.tick()

        for actor in self.carla.world.get_actors().filter('vehicle.*'):

            # 璺宠繃宸茬粡鏄犲皠涓?鈥淪UMO鈫扖ARLA鈥?鐨勮溅杈?
            if actor.id in self.sumo2carla_ids.values():
                continue

            # 浠呮妸 鈥淐ARLA 鑷繁鐢熸垚銆佸皻鏈槧灏勫埌 SUMO鈥?鐨勮溅杈嗗杩涘幓涓€娆?
            if actor.id not in self.carla.spawned_actors and actor.id not in self.carla2sumo_ids:
                self.carla.spawned_actors.add(actor.id)

        # --------------------------------------------------------------------------
        # 1-a 澶勭悊 SUMO 绔柊鐢熸垚 / 宸插埌杈捐溅杈嗭紙CARLA 渚х殑鐢熸垚涓庨攢姣侊級
        # --------------------------------------------------------------------------
        # 鈶?鏂拌溅锛歋UMO 鈫?CARLA
        sumo_spawned = self.sumo.spawned_actors - set(self.carla2sumo_ids.values())
        for sumo_id in sumo_spawned:
            self.sumo.subscribe(sumo_id)
            s_actor = self.sumo.get_actor(sumo_id)

            vtype_id = s_actor.type_id  # like "Human_driven_car"
            bp_name = self.vtype2bp.get(vtype_id, "vehicle.tesla.model3")
            bp = BridgeHelper.blueprint_library.find(bp_name)

            if bp is None:
                continue

            # ---- 鎵嬪姩璁剧疆棰滆壊 -----------------------------------------
            color_rgb = self.vtype2color.get(vtype_id, "255,0,0")
            if bp.has_attribute("color"):
                bp.set_attribute("color", color_rgb)

            tf = BridgeHelper.get_carla_transform(s_actor.transform, s_actor.extent)
            carla_id = self.carla.spawn_actor(bp, tf)

            if carla_id != INVALID_ACTOR_ID:
                self.sumo2carla_ids[sumo_id] = carla_id
                self.carla_extents[carla_id] = self.carla.get_actor(carla_id).bounding_box.extent

        # 鈶?宸插埌绔欙細閿€姣?CARLA 杞﹁締
        for sumo_id in self.sumo.destroyed_actors:
            carla_id = self.sumo2carla_ids.pop(sumo_id, None)
            self._sumo_previous_light_signals.pop(sumo_id, None)
            if carla_id:
                self.carla.destroy_actor(carla_id)
                self.carla_extents.pop(carla_id, None)

        # --------------------------------------------------------------------------
        # 1-b 鏋勫缓鎵归噺鎸囦护 (Transform + 鍙€夌伅鍏?
        # --------------------------------------------------------------------------
        batch = []
        pending_light_states = {}
        for sumo_id, carla_id in self.sumo2carla_ids.items():
            s_actor = self.sumo.get_actor(sumo_id)

            tf = BridgeHelper.get_carla_transform(s_actor.transform, s_actor.extent)
            batch.append(command.ApplyTransform(carla_id, tf))

            if self.sync_vehicle_lights:
                lights = self._compose_carla_lights(sumo_id, carla_id, s_actor)
                pending_light_states[carla_id] = lights
                if hasattr(command, "SetVehicleLightState"):
                    batch.append(command.SetVehicleLightState(carla_id, lights))
                else:
                    actor = self.carla.get_actor(carla_id)
                    if actor is not None:
                        actor.set_light_state(self._as_carla_light_state(lights))

        # ============================================================================
        # 2) 鍙戦€佹壒閲忔寚浠わ紱do_tick=True 鈫?鎺ㄨ繘 CARLA 涓栫晫涓€甯?
        # ============================================================================
        if batch:
            self.carla.client.apply_batch_sync(batch, True)
        else:
            # 娌℃湁杞﹁締闇€瑕佹洿鏂版椂浠嶉渶淇濇寔鍚屾
            self.carla.world.tick()

        # Apply lights directly as well. This keeps light sync robust for CARLA builds where
        # SetVehicleLightState is missing or does not visually update physics-disabled actors.
        if self.sync_vehicle_lights:
            for carla_id, lights in pending_light_states.items():
                actor = self.carla.get_actor(carla_id)
                if actor is not None:
                    actor.set_light_state(self._as_carla_light_state(lights))

        # ============================================================================
        # 3) 鑾峰彇鏈抚蹇収锛岀敤浜?CARLA 鉃?SUMO 鏇存柊
        # ============================================================================
        snapshot = self.carla.world.get_snapshot()
        snap_table = {s.id: s for s in snapshot}

        stale_carla_ids = [
            carla_id for carla_id in list(self.carla2sumo_ids.keys())
            if carla_id not in snap_table
        ]
        for carla_id in stale_carla_ids:
            self._destroy_sumo_actor_for_carla_actor(carla_id, 'missing from CARLA snapshot')

        # --------------------------------------------------------------------------
        # 3-a 澶勭悊 CARLA 绔柊鐢熸垚 / 宸查攢姣佽溅杈嗭紙SUMO 渚х殑鐢熸垚涓庨攢姣侊級
        # --------------------------------------------------------------------------
        carla_spawned = self.carla.spawned_actors - set(self.carla2sumo_ids.keys())
        for carla_id in carla_spawned:
            c_actor = self.carla.get_actor(carla_id)
            if c_actor is None:
                self.carla.spawned_actors.discard(carla_id)
                continue
            vtype = BridgeHelper.get_sumo_vtype(c_actor)
            if vtype is None:
                continue
            color = c_actor.attributes.get("color") if self.sync_vehicle_color else None
            sumo_id = self.sumo.spawn_actor(vtype, color)
            if sumo_id != INVALID_ACTOR_ID:
                self.carla2sumo_ids[carla_id] = sumo_id
                self.sumo.subscribe(sumo_id)

                self.carla_extents[carla_id] = c_actor.bounding_box.extent

        for carla_id in list(self.carla.destroyed_actors):
            self._destroy_sumo_actor_for_carla_actor(carla_id, 'reported by CARLA destroyed_actors')

        # --------------------------------------------------------------------------
        # 3-b 鏇存柊 CARLA 杞﹁締鍦?SUMO 涓殑浣嶇疆
        # --------------------------------------------------------------------------
        for carla_id, sumo_id in list(self.carla2sumo_ids.items()):
            snap = snap_table.get(carla_id)
            if snap is None:
                self._destroy_sumo_actor_for_carla_actor(carla_id, 'missing during SUMO update')
                continue

            sumo_tf = BridgeHelper.get_sumo_transform(
                snap.get_transform(),
                self.carla_extents[carla_id])

            if not self.sumo.synchronize_vehicle(sumo_id, sumo_tf, None):
                self._destroy_sumo_actor_for_carla_actor(
                    carla_id,
                    'SUMO vehicle was not available during synchronization')

        # --------------------------------------------------------------------------
        # 3-c 浜ら€氱伅鍚屾锛堝彲閫夛級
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
                                     args.sumo_port, args.sumo_gui, args.client_order,
                                     args.sumo_output_dir, args.sumo_output_prefix,
                                     args.sumo_fcd_output, args.sumo_tripinfo_output,
                                     args.sumo_summary_output, args.sumo_vehroute_output,
                                     args.sumo_emission_output, args.sumo_log_output,
                                     args.sumo_no_step_log)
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
    argparser.add_argument('--sumo-output-dir',
                           default=None,
                           help='directory for SUMO output files (default: current working directory)')
    argparser.add_argument('--sumo-output-prefix',
                           default=None,
                           help='prefix for generated SUMO output files (default: SUMO config name)')
    argparser.add_argument('--sumo-fcd-output',
                           action='store_true',
                           help='write SUMO floating car data for each timestep')
    argparser.add_argument('--sumo-tripinfo-output',
                           action='store_true',
                           help='write SUMO per-vehicle trip summary output')
    argparser.add_argument('--sumo-summary-output',
                           action='store_true',
                           help='write SUMO simulation summary output')
    argparser.add_argument('--sumo-vehroute-output',
                           action='store_true',
                           help='write SUMO vehicle route output')
    argparser.add_argument('--sumo-emission-output',
                           action='store_true',
                           help='write SUMO emission output')
    argparser.add_argument('--sumo-log-output',
                           action='store_true',
                           help='write SUMO message log output')
    argparser.add_argument('--sumo-no-step-log',
                           action='store_true',
                           help='suppress SUMO per-step console logs')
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
