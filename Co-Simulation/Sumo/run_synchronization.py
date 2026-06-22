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
import random
import signal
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
                 sync_vehicle_lights=False,
                 sync_radius=300.0,
                 weave_interval=35.0,
                 weave_radius=150.0,
                 weave_types='Aggressive_car_type2,Aggressive_car_type3',
                 cutin_interval=14.0,
                 min_ahead=10,
                 global_aggression=False):

        self.sumo = sumo_simulation
        self.carla = carla_simulation

        self.tls_manager = tls_manager
        self.sync_vehicle_color = sync_vehicle_color
        self.sync_vehicle_lights = sync_vehicle_lights
        # Performance: SUMO simulates the FULL demand, but CARLA only
        # materializes vehicles within sync_radius of the hero/ego vehicle
        # (0 = materialize everything, old behaviour).  A 50 m hysteresis
        # band avoids spawn/despawn churn at the boundary.  Without a hero
        # in the world, nothing is materialized yet.
        self.sync_radius = max(0.0, float(sync_radius))
        self.despawn_radius = self.sync_radius + 50.0
        self._sumo_unsynced = set()   # alive in SUMO, no CARLA actor (yet)
        self._hero_notified = False
        self._hero_carla_id = None

        # Forced-weave controller: lateral aggression as a CONTROLLED
        # manipulation. Each aggressive AV near the ego is commanded to
        # change lanes on average every weave_interval seconds (cut-ins
        # into the ego's own lane are preferred when geometrically
        # plausible). 0 disables. Emergent lane changes from the vType
        # parameters continue on top of this.
        self.weave_interval = max(0.0, float(weave_interval))
        self.weave_radius = max(0.0, float(weave_radius))
        # debug switch: when True, ALL session AVs are aggressive corridor-wide
        # (promoted everywhere, never demoted) so the surrounding lane-change
        # behaviour can be observed WITHOUT an ego; default False keeps lateral
        # aggression a bubble property localized to the ego's vicinity.
        self.global_aggression = bool(global_aggression)
        self.weave_types = {t.strip() for t in weave_types.split(',') if t.strip()}
        self._weave_block_until = {}   # sumo_id -> sim time when allowed again
        self._weave_type_cache = {}    # sumo_id -> bool (is a weave target)
        self._edge_passenger_lanes = {}  # edge id -> [lane indexes]

        # Aggression is a BUBBLE property: session AVs spawn as *_dormant
        # (normal lane-change behaviour). Inside weave_radius of the ego
        # they are promoted to the aggressive type via traci setType and
        # demoted again on leaving (+30 m hysteresis). Outside the bubble
        # the corridor flows like a normal highway -- corridor-wide
        # aggression caused congestion (2026-06-12).
        self.aggro_map = {
            'Aggressive_car_type2_dormant': 'Aggressive_car_type2',
            'Aggressive_car_type3_dormant': 'Aggressive_car_type3',
        }
        self._aggro_inverse = {v: k for k, v in self.aggro_map.items()}
        self._dormant_info = {}   # sumo_id -> (dormant, active) | None
        self._promoted = set()

        # Ego-directed cut-in scheduler: guarantees the participant
        # INTERACTS with an aggressive manoeuvre 1-2 times per minute. On a
        # randomized cadence (uniform 0.75-1.5 x cutin_interval), one
        # promoted AV that sits 5-45 m AHEAD of the ego in an adjacent lane
        # is commanded into the ego's lane (gap-checked, so the manoeuvre
        # is aggressive but completable). Direction is resolved purely from
        # lane-centerline geometry -- no TraCI queries on the ego's ghost
        # twin (those crash SUMO).
        self.cutin_interval = max(0.0, float(cutin_interval))
        self._next_cutin = 0.0   # first cut-in as soon as a candidate exists
        self._cutin_times = []   # governor: cap at 2 cut-ins per rolling 60 s
        self._cutin_block = {}   # own cooldown ledger: cut-ins take priority
                                 # over (and are not starved by) ambient weaves
        self._lcmode_restore = {}  # sumo_id -> sim time to restore the default
                                   # laneChangeMode after a forced cut-in
        self._cutin_checks = {}    # sumo_id -> (due, wanted_lane, from_lane)
        # commitment latch: promoted AVs pinned mid-crossing to FORCE the
        # change to complete (sumo_id -> lane index when pinned)
        self._committing = {}
        # merge speed-assist: promoted AVs given a temporary higher speed cap
        # so they accelerate past a fast follower and complete a blocked lane
        # change (sumo_id -> (restore_time, original max speed))
        self._speed_assist = {}

        # Density keeper: natural platooning leaves empty stretches with no
        # interactions. Every 2 s, if fewer than min_ahead vehicles are
        # within 300 m AHEAD of the ego (same carriageway), vehicles from
        # far BEHIND (>450 m, outside the materialization bubble = invisible
        # to the participant) are teleported in SUMO to 330-480 m ahead
        # (also invisible) so the road ahead is never empty.
        self.min_ahead = max(0, int(min_ahead))
        self._next_density_check = 0.0
        self._east_corridor = None   # lazy: [(edge, start_x_carla, length)]
        self._lane_y_cache = {}   # lane id -> CARLA y of lane centre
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

        # NOTE: do NOT create a TrafficManager here. Co-simulation never uses
        # autopilot (SUMO drives every NPC as a physics-off puppet), and
        # instantiating the client-side TM crashes this process on Map_v1:
        # TM builds its road graph from the map and dereferences a null
        # shared_ptr (boost "px != 0" abort) on road networks with
        # disconnected components -- same root cause as the set_autopilot()
        # crash guarded against in dualcontrol.py.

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

        hero_location = None
        for actor in self.carla.world.get_actors().filter('vehicle.*'):

            if (hero_location is None and
                    actor.attributes.get('role_name', '') in ('hero', 'ego', 'ego_vehicle')):
                hero_location = actor.get_transform().location
                self._hero_carla_id = actor.id
                if not self._hero_notified:
                    logging.info('hero vehicle found; materializing traffic within %.0f m',
                                 self.sync_radius)
                    self._hero_notified = True

            # 璺宠繃宸茬粡鏄犲皠涓?鈥淪UMO鈫扖ARLA鈥?鐨勮溅杈?
            if actor.id in self.sumo2carla_ids.values():
                continue

            # 浠呮妸 鈥淐ARLA 鑷繁鐢熸垚銆佸皻鏈槧灏勫埌 SUMO鈥?鐨勮溅杈嗗杩涘幓涓€娆?
            if actor.id not in self.carla.spawned_actors and actor.id not in self.carla2sumo_ids:
                self.carla.spawned_actors.add(actor.id)

        if self.sync_radius > 0 and hero_location is None and not self._hero_notified:
            logging.info('sync-radius %.0f m active: SUMO simulates all traffic, but it only '
                         'appears in CARLA once a hero/ego vehicle exists', self.sync_radius)
            self._hero_notified = True

        # --------------------------------------------------------------------------
        # 1-a 澶勭悊 SUMO 绔柊鐢熸垚 / 宸插埌杈捐溅杈嗭紙CARLA 渚х殑鐢熸垚涓庨攢姣侊級
        # --------------------------------------------------------------------------
        # 鈶?鏂拌溅锛歋UMO 鈫?CARLA
        sumo_spawned = self.sumo.spawned_actors - set(self.carla2sumo_ids.values())
        for sumo_id in sumo_spawned:
            self.sumo.subscribe(sumo_id)
        for sumo_id in sorted(sumo_spawned | self._sumo_unsynced):
            self._sumo_unsynced.discard(sumo_id)
            if sumo_id in self.sumo.destroyed_actors:
                continue
            s_actor = self.sumo.get_actor(sumo_id)
            if s_actor is None:
                # already left the SUMO simulation (arrived at the corridor
                # end this very step); nothing to materialize
                continue

            # materialize only inside the bubble around the hero
            # (sync_radius 0 = everywhere, old behaviour)
            tf = BridgeHelper.get_carla_transform(s_actor.transform, s_actor.extent)
            if self.sync_radius > 0:
                if (hero_location is None or
                        tf.location.distance(hero_location) > self.sync_radius):
                    self._sumo_unsynced.add(sumo_id)
                    continue

            vtype_id = s_actor.type_id  # like "Human_driven_car"
            bp_name = self.vtype2bp.get(vtype_id, "vehicle.tesla.model3")
            bp = BridgeHelper.blueprint_library.find(bp_name)

            if bp is None:
                continue

            # ---- 鎵嬪姩璁剧疆棰滆壊 -----------------------------------------
            color_rgb = self.vtype2color.get(vtype_id, "255,0,0")
            if bp.has_attribute("color"):
                bp.set_attribute("color", color_rgb)

            carla_id = self.carla.spawn_actor(bp, tf)

            if carla_id != INVALID_ACTOR_ID:
                self.sumo2carla_ids[sumo_id] = carla_id
                self.carla_extents[carla_id] = self.carla.get_actor(carla_id).bounding_box.extent
            else:
                # spawn blocked (e.g. overlap at the spot); retry next tick
                self._sumo_unsynced.add(sumo_id)

        # 鈶?宸插埌绔欙細閿€姣?CARLA 杞﹁締
        for sumo_id in self.sumo.destroyed_actors:
            carla_id = self.sumo2carla_ids.pop(sumo_id, None)
            self._sumo_unsynced.discard(sumo_id)
            self._promoted.discard(sumo_id)
            self._committing.pop(sumo_id, None)
            self._speed_assist.pop(sumo_id, None)
            self._dormant_info.pop(sumo_id, None)
            self._sumo_previous_light_signals.pop(sumo_id, None)
            if carla_id:
                self.carla.destroy_actor(carla_id)
                self.carla_extents.pop(carla_id, None)

        # --------------------------------------------------------------------------
        # 1-b 鏋勫缓鎵归噺鎸囦护 (Transform + 鍙€夌伅鍏?
        # --------------------------------------------------------------------------
        batch = []
        pending_light_states = {}
        for sumo_id, carla_id in list(self.sumo2carla_ids.items()):
            s_actor = self.sumo.get_actor(sumo_id)
            if s_actor is None:
                # vanished from SUMO between ticks; drop its CARLA twin
                self.carla.destroy_actor(carla_id)
                self.carla_extents.pop(carla_id, None)
                self._sumo_previous_light_signals.pop(sumo_id, None)
                del self.sumo2carla_ids[sumo_id]
                continue

            tf = BridgeHelper.get_carla_transform(s_actor.transform, s_actor.extent)
            if (self.sync_radius > 0 and hero_location is not None and
                    tf.location.distance(hero_location) > self.despawn_radius):
                # left the bubble: keep simulating in SUMO, drop the CARLA actor
                self.carla.destroy_actor(carla_id)
                self.carla_extents.pop(carla_id, None)
                self._sumo_previous_light_signals.pop(sumo_id, None)
                del self.sumo2carla_ids[sumo_id]
                self._sumo_unsynced.add(sumo_id)
                continue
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
        self._update_aggro_bubble(hero_location)
        self._keep_density_ahead(hero_location, traci.simulation.getTime())
        self._maybe_force_cutin(hero_location,
                                traci.simulation.getTime())
        self._force_aggressive_weaves(hero_location)
        self._enforce_lane_change_commitment(hero_location,
                                             traci.simulation.getTime())
        self._tick_speed_assists(traci.simulation.getTime())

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

    # never steer/relocate vehicles ONTO the ramp acceleration lane: it dies
    # at the 22#1 taper and vehicles pinned there jam the merge area
    # (regenerate this set if the road network changes)
    # one ramp-acceleration-lane entry per map (each net contains only one of
    # these edges, so listing both is safe): Map_v1 22#2 / Highway_v1 13#2
    FORCE_TARGET_EXCLUDE = {("22#2", 3), ("13#2", 3)}
    # eastbound experiment corridors; the first whose edges all exist in the
    # loaded net is used (so the same controller serves both maps)
    EAST_CORRIDORS = (("1", "7", "13#2", "13#1", "13#0"),     # Highway_v1
                      ("28", "27", "22#2", "22#1", "22#0"))    # Map_v1

    def _passenger_lanes(self, edge):
        """Lane indexes on `edge` usable as forced-manoeuvre targets (cached)."""
        lanes = self._edge_passenger_lanes.get(edge)
        if lanes is None:
            lanes = []
            try:
                for idx in range(traci.edge.getLaneNumber(edge)):
                    lane_id = '%s_%d' % (edge, idx)
                    # CAUTION: on netconvert --opendrive.import-all-lanes
                    # nets, border/shoulder lanes report an EMPTY allowed
                    # list (which TraCI doc semantics would read as "all
                    # allowed"). Forcing a car onto a 0.5 m border lane
                    # crashes SUMO's sublane model, so require a real,
                    # driveable passenger lane on all three counts:
                    if traci.lane.getWidth(lane_id) < 2.5:
                        continue
                    if 'passenger' in traci.lane.getDisallowed(lane_id):
                        continue
                    allowed = traci.lane.getAllowed(lane_id)
                    if allowed and 'passenger' not in allowed:
                        continue
                    if (edge, idx) in self.FORCE_TARGET_EXCLUDE:
                        continue
                    lanes.append(idx)
            except traci.exceptions.TraCIException:
                lanes = []
            self._edge_passenger_lanes[edge] = lanes
        return lanes

    def _update_aggro_bubble(self, hero_location):
        """Promote/demote dormant aggressive AVs.

        Default (bubble) mode: promote within weave_radius of the ego, demote
        on leaving (+30 m hysteresis). Global mode (--global-aggression, a
        debug switch): promote EVERY session AV corridor-wide and never demote,
        so the surrounding lane-change behaviour can be observed without an ego
        vehicle in the world."""
        if self.global_aggression:
            try:
                candidates = set(traci.vehicle.getIDList()) - \
                    set(self.carla2sumo_ids.values())
            except traci.exceptions.TraCIException:
                return
        elif self.weave_radius > 0:
            candidates = set(self.sumo2carla_ids.keys()) | set(self._promoted)
        else:
            return
        demote_radius = self.weave_radius + 30.0
        for sumo_id in candidates:
            info = self._dormant_info.get(sumo_id, 'UNSEEN')
            if info == 'UNSEEN':
                try:
                    type_id = traci.vehicle.getTypeID(sumo_id)
                except traci.exceptions.TraCIException:
                    continue
                if type_id in self.aggro_map:
                    info = (type_id, self.aggro_map[type_id])
                elif type_id in self._aggro_inverse:
                    info = (self._aggro_inverse[type_id], type_id)
                    self._promoted.add(sumo_id)
                else:
                    info = None
                self._dormant_info[sumo_id] = info
            if info is None:
                continue
            dormant_type, active_type = info
            if self.global_aggression:
                # corridor-wide: promote once, never demote
                if sumo_id not in self._promoted:
                    try:
                        traci.vehicle.setType(sumo_id, active_type)
                        self._promoted.add(sumo_id)
                    except traci.exceptions.TraCIException:
                        pass
                continue
            dist = None
            if hero_location is not None:
                s_actor = self.sumo.get_actor(sumo_id)
                if s_actor is not None:
                    tf = BridgeHelper.get_carla_transform(
                        s_actor.transform, s_actor.extent)
                    # SAME carriageway only (|dy| <= 12 m): the opposing
                    # roadway passes within the spherical radius and was
                    # soaking up half the aggression budget on oncoming
                    # cars the participant barely notices
                    if abs(tf.location.y - hero_location.y) <= 12.0:
                        dist = tf.location.distance(hero_location)
            try:
                if sumo_id in self._promoted:
                    if dist is None or dist > demote_radius:
                        traci.vehicle.setType(sumo_id, dormant_type)
                        self._promoted.discard(sumo_id)
                elif dist is not None and dist <= self.weave_radius:
                    traci.vehicle.setType(sumo_id, active_type)
                    self._promoted.add(sumo_id)
            except traci.exceptions.TraCIException:
                continue

    def _lane_center_carla_y(self, edge, index):
        """CARLA y of a lane's centerline midpoint (cached)."""
        lane_id = '%s_%d' % (edge, index)
        y = self._lane_y_cache.get(lane_id)
        if y is None:
            try:
                shape = traci.lane.getShape(lane_id)
            except traci.exceptions.TraCIException:
                return None
            mid = shape[len(shape) // 2]
            y = BridgeHelper.offset[1] - mid[1]   # sumo y -> carla y
            self._lane_y_cache[lane_id] = y
        return y

    def _maybe_force_cutin(self, hero_location, now):
        """On schedule, command one nearby promoted AV to cut into the
        ego's lane from shortly ahead."""
        # verification: 3 s after each command, log what actually happened
        for vid, (due, wanted, from_lane) in list(self._cutin_checks.items()):
            if now >= due:
                try:
                    got = traci.vehicle.getLaneIndex(vid)
                    lat = traci.vehicle.getLateralLanePosition(vid)
                    logging.info('cut-in RESULT: %s lane=%d (was %d, wanted %d) '
                                 'latoffset=%.2f', vid, got, from_lane, wanted, lat)
                except traci.exceptions.TraCIException:
                    logging.info('cut-in RESULT: %s already left the simulation', vid)
                del self._cutin_checks[vid]

        # restore default lane-change behaviour after completed cut-ins
        for vid, due in list(self._lcmode_restore.items()):
            if now >= due:
                try:
                    traci.vehicle.setLaneChangeMode(vid, 1621)
                except traci.exceptions.TraCIException:
                    pass
                del self._lcmode_restore[vid]
                self._committing.pop(vid, None)

        if self.cutin_interval <= 0 or hero_location is None:
            return
        if now < self._next_cutin:
            return
        # governor: never exceed 2 ego-directed cut-ins per rolling minute
        self._cutin_times = [t for t in self._cutin_times if now - t < 60.0]
        if len(self._cutin_times) >= 2:
            self._next_cutin = now + 10.0
            return
        # pick the CLOSEST eligible candidate: with a participant driving
        # faster than the AVs, candidates enter the window from its far
        # edge -- first-found selection produced cut-ins 38 m ahead that
        # nobody perceives as an interaction
        ranked = []
        for sumo_id in list(self._promoted):
            if now < self._cutin_block.get(sumo_id, 0.0):
                continue
            s_actor = self.sumo.get_actor(sumo_id)
            if s_actor is None:
                continue
            tf = BridgeHelper.get_carla_transform(s_actor.transform, s_actor.extent)
            dx = tf.location.x - hero_location.x      # eastbound corridor: +x = ahead
            dy = tf.location.y - hero_location.y
            if 5.0 < dx < 32.0 and 2.0 <= abs(dy) <= 5.5:
                ranked.append((dx, sumo_id))
        ranked.sort()
        for dx, sumo_id in ranked:
            try:
                edge = traci.vehicle.getRoadID(sumo_id)
                if edge.startswith(':'):
                    continue
                current = traci.vehicle.getLaneIndex(sumo_id)
                best, best_err = None, None
                for cand in (current - 1, current + 1):
                    if cand not in self._passenger_lanes(edge):
                        continue
                    lane_y = self._lane_center_carla_y(edge, cand)
                    if lane_y is None:
                        continue
                    err = abs(lane_y - hero_location.y)
                    if best is None or err < best_err:
                        best, best_err = cand, err
                # only accept if the best candidate really is the ego's lane
                if best is None or best_err is None or best_err > 1.8:
                    continue
                if best > current:
                    leaders = traci.vehicle.getLeftLeaders(sumo_id)
                    followers = traci.vehicle.getLeftFollowers(sumo_id)
                else:
                    leaders = traci.vehicle.getRightLeaders(sumo_id)
                    followers = traci.vehicle.getRightFollowers(sumo_id)
                if not all(d > 3.0 for _n, d in leaders) or \
                   not all(d > 1.5 for _n, d in followers):
                    continue
                logging.info('cut-in cmd: %s edge=%s lane %d -> %d (dx=%.0f m, '
                             'heroY=%.1f targetLaneY=%s)',
                             sumo_id, edge, current, best, dx,
                             hero_location.y,
                             self._lane_center_carla_y(edge, best))
                self._cutin_checks[sumo_id] = (now + 3.0, best, current)
                # laneChangeMode 0: actually EXECUTE the TraCI request.
                # With the default mode SUMO's internal safety veto silently
                # blocked every cut-in in front of the (faster) ego -- the
                # commands were issued but never happened.
                traci.vehicle.setLaneChangeMode(sumo_id, 0)
                traci.vehicle.changeLane(sumo_id, best, 10.0)
                # a brief deceleration after cutting in creates the closing
                # pressure that makes the manoeuvre register as aggressive
                try:
                    speed_now = traci.vehicle.getSpeed(sumo_id)
                    # a firm 22 % speed drop over 3 s after cutting in creates
                    # the closing pressure that makes the manoeuvre register as
                    # aggressive -- the participant must lift off / brake
                    traci.vehicle.slowDown(sumo_id, max(5.0, speed_now * 0.78), 3.0)
                except traci.exceptions.TraCIException:
                    pass
                self._lcmode_restore[sumo_id] = now + 10.0
                self._weave_block_until[sumo_id] = now + 15.0
                self._cutin_block[sumo_id] = now + 20.0
                self._cutin_times.append(now)
                self._next_cutin = now + random.uniform(
                    0.75 * self.cutin_interval, 1.5 * self.cutin_interval)
                return
            except traci.exceptions.TraCIException:
                continue
        # nobody eligible right now; keep trying every tick

    def _east_corridor_map(self):
        """Eastbound carriageway as [(edge, carla_x_at_start, length)]."""
        if self._east_corridor is None:
            for edges in self.EAST_CORRIDORS:
                corridor, ok = [], True
                for edge in edges:
                    try:
                        lane_id = "%s_%d" % (edge,
                                             self._passenger_lanes(edge)[0])
                        shape = traci.lane.getShape(lane_id)
                        length = traci.lane.getLength(lane_id)
                    except (traci.exceptions.TraCIException, IndexError):
                        ok = False
                        break
                    start_x = shape[0][0] - BridgeHelper.offset[0]  # sumo->carla
                    corridor.append((edge, start_x, length))
                if ok and corridor:
                    self._east_corridor = corridor
                    break
            else:
                return []   # no known corridor present in this net
        return self._east_corridor

    def _keep_density_ahead(self, hero_location, now):
        if self.min_ahead <= 0 or hero_location is None:
            return
        if now < self._next_density_check:
            return
        self._next_density_check = now + 2.0

        ego_twins = set(self.carla2sumo_ids.values())
        positions = []
        for vid in traci.vehicle.getIDList():
            if vid in ego_twins:
                continue
            s_actor = self.sumo.get_actor(vid)
            if s_actor is None:
                continue
            tf = BridgeHelper.get_carla_transform(s_actor.transform,
                                                  s_actor.extent)
            if abs(tf.location.y - hero_location.y) > 12.0:
                continue
            positions.append((vid, tf.location.x))

        hero_x = hero_location.x
        ahead = sum(1 for _v, x in positions if 0.0 < x - hero_x <= 300.0)
        if ahead >= self.min_ahead:
            return
        corridor = self._east_corridor_map()
        if not corridor:
            return
        donors = sorted((p for p in positions if p[1] - hero_x < -450.0),
                        key=lambda p: p[1])
        moved = 0
        for vid, _x in donors:
            if moved >= min(3, self.min_ahead - ahead):
                break
            for _attempt in range(6):
                slot_x = hero_x + random.uniform(330.0, 480.0)
                target = None
                for edge, start_x, length in corridor:
                    if start_x <= slot_x < start_x + length - 15.0:
                        target = (edge, slot_x - start_x)
                        break
                if target is None:
                    break   # ego close to the east end; no room ahead
                edge, lane_pos = target
                lanes = self._passenger_lanes(edge)
                if not lanes:
                    continue
                lane = random.choice(lanes)
                lane_id = "%s_%d" % (edge, lane)
                try:
                    occupants = traci.lane.getLastStepVehicleIDs(lane_id)
                    if any(abs(traci.vehicle.getLanePosition(o) - lane_pos) < 16.0
                           for o in occupants):
                        continue
                    traci.vehicle.moveTo(vid, lane_id, lane_pos)
                    logging.info('density keeper: %s -> %s @%.0f m '
                                 '(ahead count was %d)', vid, lane_id,
                                 lane_pos, ahead)
                    moved += 1
                except traci.exceptions.TraCIException:
                    continue
                break

    def _force_aggressive_weaves(self, hero_location):
        """Command aggressive AVs near the ego to perform lane changes.

        Makes lateral aggression a controlled manipulation instead of an
        emergent maybe: every weave-type AV within weave_radius of the ego
        is forced to attempt a lane change on average every weave_interval
        seconds (15 s per-vehicle cooldown). When the AV is shortly ahead
        of the ego in an adjacent lane, the change is directed INTO the
        ego's lane -- a textbook cut-in, the most clearly perceived
        aggressive manoeuvre."""
        if self.weave_interval <= 0:
            return
        if (not self.global_aggression and self.weave_radius > 0
                and hero_location is None):
            return
        now = traci.simulation.getTime()
        probability = self.carla.step_length / self.weave_interval
        # NOTE: deliberately NO TraCI queries on the ego's SUMO twin here --
        # road/lane queries on the externally moveToXY-controlled ghost
        # vehicle proved to crash SUMO 1.23.1. Forced weaves therefore pick
        # a random direction; near the ego, half of them still cut towards
        # the ego's lane.

        if self.global_aggression:
            # debug: every corridor-wide promoted AV weaves (no ego needed)
            candidates = list(self._promoted)
        elif self.weave_radius > 0:
            # only PROMOTED vehicles (inside the aggression bubble) weave
            candidates = [v for v in self._promoted if v in self.sumo2carla_ids]
        else:
            # corridor-wide legacy mode (tooling): every aggressive AV in
            # SUMO weaves at the same average rate
            candidates = [v for v in traci.vehicle.getIDList()
                          if v not in self.carla2sumo_ids.values()]

        for sumo_id in candidates:
            veh_probability = probability
            if not self.global_aggression and self.weave_radius <= 0:
                is_target = self._weave_type_cache.get(sumo_id)
                if is_target is None:
                    try:
                        is_target = traci.vehicle.getTypeID(sumo_id) in self.weave_types
                    except traci.exceptions.TraCIException:
                        continue
                    self._weave_type_cache[sumo_id] = is_target
                if not is_target:
                    continue
            else:
                # dose equalisation: the slow lateral-only AV (type2) gets
                # far fewer emergent overtaking chances near the ego than
                # the fast type3, so its forced interval is halved
                info = self._dormant_info.get(sumo_id)
                if info and info[1] == 'Aggressive_car_type2':
                    veh_probability = probability * 2.0
            if now < self._weave_block_until.get(sumo_id, 0.0):
                continue
            if random.random() >= veh_probability:
                continue

            try:
                edge = traci.vehicle.getRoadID(sumo_id)
                if edge.startswith(':'):
                    continue
                current = traci.vehicle.getLaneIndex(sumo_id)
                lanes = self._passenger_lanes(edge)
                targets = [l for l in (current - 1, current + 1) if l in lanes]
                # FEASIBILITY check: only command a change that can actually
                # be completed (aggressively small but real gaps). Blindly
                # forced changes made vehicles lean into occupied lanes for
                # 2 s and snap back -- the "squeezing with no room" artefact.
                feasible = []
                own_speed = traci.vehicle.getSpeed(sumo_id)
                fast_blocker = 0.0   # speed of a close, faster follower blocking
                for cand in targets:
                    if cand > current:   # higher index = further left
                        leaders = traci.vehicle.getLeftLeaders(sumo_id)
                        followers = traci.vehicle.getLeftFollowers(sumo_id)
                    else:
                        leaders = traci.vehicle.getRightLeaders(sumo_id)
                        followers = traci.vehicle.getRightFollowers(sumo_id)
                    if all(d > 4.0 for _n, d in leaders) and \
                       all(d > 2.0 for _n, d in followers):
                        feasible.append((cand, followers))
                    else:
                        # blocked: if a CLOSE, FASTER follower is the reason,
                        # remember it so we can accelerate past it (the
                        # "rear car approaches fast -> change fails" case)
                        for fid, d in followers:
                            if d < 12.0:
                                try:
                                    fs = traci.vehicle.getSpeed(fid)
                                except traci.exceptions.TraCIException:
                                    continue
                                if fs > own_speed + 0.5:
                                    fast_blocker = max(fast_blocker, fs)
                if not feasible:
                    # accelerate to take the gap instead of giving up, then
                    # retry shortly once the extra speed has built up
                    if fast_blocker > 0.0:
                        self._bump_speed_for_merge(sumo_id, own_speed,
                                                   fast_blocker, now)
                    self._weave_block_until[sumo_id] = now + 2.0
                    continue
                target, target_followers = random.choice(feasible)
                logging.info('weave cmd: %s edge=%s lane %d -> %d',
                             sumo_id, edge, current, target)
                # mode 512: COMMIT to the forced change -- suppress the
                # vehicle's own discretionary changes while keeping collision
                # avoidance. Without it the default mode lets SUMO defer/abort
                # the change when a gap tightens (the "leans in then snaps
                # back" hesitation). duration pins the new lane for 10 s so
                # the high lcSpeedGain cannot immediately regret it ("flicker").
                traci.vehicle.setLaneChangeMode(sumo_id, 512)
                # schedule the restore BEFORE the command so a thrown
                # changeLane can never strand the vehicle in mode 512
                self._lcmode_restore[sumo_id] = now + 10.0
                traci.vehicle.changeLane(sumo_id, target, 10.0)
                # a driver merging in front of a FASTER follower accelerates
                # to match, so the follower need not brake AND the change
                # actually completes: mode 512 otherwise DEFERS the commanded
                # change (the fast follower would have to brake) and it
                # "fails". setMaxSpeed (not the old slowDown, which was capped
                # at the AV's cruising speed) lets a slower type2 AV briefly
                # exceed its cap to take the gap; car-following still prevents
                # any rear-end. This is the "rear car approaches fast -> the
                # change sometimes fails" fix (2026-06-15).
                try:
                    own_speed = traci.vehicle.getSpeed(sumo_id)
                    fast_follower = max(
                        (traci.vehicle.getSpeed(f) for f, d in target_followers
                         if d < 40.0), default=0.0)
                    if fast_follower > own_speed + 0.5:
                        self._bump_speed_for_merge(sumo_id, own_speed,
                                                   fast_follower, now)
                except traci.exceptions.TraCIException:
                    pass
                self._weave_block_until[sumo_id] = now + 15.0
            except traci.exceptions.TraCIException:
                continue

    # LCA_* lane-change state bits (TraCI): LCA_LEFT=2 (toward a higher lane
    # index), LCA_RIGHT=4 (toward a lower one). getLateralLanePosition() is
    # measured + to the left / - to the right of the lane centre.
    _LCA_LEFT, _LCA_RIGHT = 2, 4
    COMMIT_LAT = 0.6      # |latPos| (m) past which a started change is pinned
    COMMIT_PIN = 5.0      # s to hold the forced completion under mode 512

    def _enforce_lane_change_commitment(self, hero_location, now):
        """Force a near-ego AV to COMPLETE a lane change once it is onto the
        marking, instead of hesitating and sliding back.

        SL2015 re-decides every action step and backs off whenever a gap
        tightens: a headless A/B (2026-06-15) showed ~45 % of *committed*
        crossings retreat regardless of vType tuning, because SUMO has no
        manoeuvre latch. When a promoted AV has moved COMMIT_LAT m off centre
        and the model still wants that direction, pin the change with
        changeLane()+laneChangeMode 512 -- the model can no longer abort it
        for a discretionary reason, but collision avoidance stays on, so it
        can never cause a crash; it simply finishes the move the way a real
        aggressive driver would. Direct fix for the participant's "crosses
        the line then gives up" report. Validated headless: deep-aborts
        45 % -> 34 %, completed crossings +20 %, no gridlock."""
        if self.weave_radius <= 0 or hero_location is None:
            return
        for sumo_id in list(self._promoted):
            if sumo_id not in self.sumo2carla_ids:
                continue
            # leave alone vehicles already under a cut-in / weave / commit cmd
            if (sumo_id in self._committing or sumo_id in self._lcmode_restore
                    or now < self._weave_block_until.get(sumo_id, 0.0)):
                continue
            try:
                lat = traci.vehicle.getLateralLanePosition(sumo_id)
                if abs(lat) < self.COMMIT_LAT:        # fast path: near centre
                    continue
                edge = traci.vehicle.getRoadID(sumo_id)
                if edge.startswith(':'):
                    continue
                current = traci.vehicle.getLaneIndex(sumo_id)
                direction = 1 if lat > 0 else -1      # +lat = left = +index
                if current + direction not in self._passenger_lanes(edge):
                    continue
                want = self._LCA_LEFT if direction > 0 else self._LCA_RIGHT
                _state, state_traci = traci.vehicle.getLaneChangeState(
                    sumo_id, direction)
                if not (state_traci & want):
                    # not actually trying to go that way (e.g. settling into
                    # the new lane after a completed change) -- don't drag it
                    continue
                traci.vehicle.setLaneChangeMode(sumo_id, 512)
                self._lcmode_restore[sumo_id] = now + self.COMMIT_PIN
                self._committing[sumo_id] = current
                traci.vehicle.changeLane(sumo_id, current + direction,
                                         self.COMMIT_PIN)
            except traci.exceptions.TraCIException:
                self._committing.pop(sumo_id, None)
                continue

    ASSIST_PIN = 5.0      # s to hold a temporary speed cap for a merge

    def _tick_speed_assists(self, now):
        """Restore the original speed cap for AVs whose merge speed-assist
        (see _bump_speed_for_merge) has expired."""
        for vid, (due, orig_max) in list(self._speed_assist.items()):
            if now >= due:
                try:
                    traci.vehicle.setMaxSpeed(vid, orig_max)
                except traci.exceptions.TraCIException:
                    pass
                self._speed_assist.pop(vid, None)

    def _bump_speed_for_merge(self, sumo_id, own_speed, blocker_speed, now):
        """Temporarily raise an AV's speed cap so it ACCELERATES past a fast,
        closing follower and can complete a lane change that would otherwise
        fail -- a real aggressive driver speeds up to take the gap instead of
        giving up (participant report: "when a rear car approaches fast the
        change sometimes fails"). Uses setMaxSpeed, NOT setSpeed, so the
        car-following model still governs the gap to its own leader -- it can
        never rear-end anyone, it just accelerates harder. The bump is capped
        at +2.5 m/s (so a session-3 lateral-only AV does not turn into a fast
        one) and restored after ASSIST_PIN s; applied equally to type2/type3
        so the id3/id4 gradient stays clean. SUMO does not expose the
        blocked-by-follower lane-change-state bits in practice (verified with
        _lca_probe.py), so the trigger is the forced weave's own
        feasibility check, where a fast follower is the concrete blocker."""
        if sumo_id in self._speed_assist:
            return
        try:
            orig_max = traci.vehicle.getMaxSpeed(sumo_id)
            # cap at the LANE limit, not getAllowedSpeed: the latter already
            # folds in the vehicle's own maxSpeed (so for a 20.1 m/s type2 it
            # returns 20.1 and the bump would be a no-op). getMaxSpeed on the
            # lane is the road limit (~24.6).
            lane_limit = traci.lane.getMaxSpeed(traci.vehicle.getLaneID(sumo_id))
            target = min(blocker_speed + 1.5, orig_max + 2.5, lane_limit)
            if target <= orig_max + 0.3:
                return   # already fast enough for the bump to matter
            traci.vehicle.setMaxSpeed(sumo_id, target)
            self._speed_assist[sumo_id] = (now + self.ASSIST_PIN, orig_max)
            logging.info('merge accel: %s %.1f->%.1f m/s (fast follower %.1f)',
                         sumo_id, orig_max, target, blocker_speed)
        except traci.exceptions.TraCIException:
            self._speed_assist.pop(sumo_id, None)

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
                                     args.sumo_no_step_log, args.sumo_lanechange_output)
    carla_simulation = CarlaSimulation(args.carla_host, args.carla_port, args.step_length)
    # The launcher's Stop button sends CTRL_BREAK. Python's DEFAULT reaction
    # to that signal is instant process death without running finally blocks,
    # which skipped close() (world left in sync mode, SUMO printing
    # "Socket reset by peer"). Turn it into a normal KeyboardInterrupt so
    # stopping is a clean shutdown.
    if hasattr(signal, 'SIGBREAK'):
        def _graceful_break(_signum, _frame):
            raise KeyboardInterrupt
        signal.signal(signal.SIGBREAK, _graceful_break)

    synchronization = SimulationSynchronization(sumo_simulation, carla_simulation, args.tls_manager,
                                                args.sync_vehicle_color, args.sync_vehicle_lights,
                                                args.sync_radius, args.weave_interval,
                                                args.weave_radius, args.weave_types,
                                                args.cutin_interval, args.min_ahead,
                                                args.global_aggression)
    consecutive_failures = 0
    ticks = 0
    next_heartbeat = 60.0
    try:
        while True:
            start = time.time()
            try:
                synchronization.tick()
                consecutive_failures = 0
                ticks += 1
                if ticks * args.step_length >= next_heartbeat:
                    logging.info('heartbeat: sim time %.0f s', ticks * args.step_length)
                    next_heartbeat += 60.0
            except traci.exceptions.FatalTraCIError as error:
                logging.error('SUMO connection lost: %s', error)
                break
            except RuntimeError as error:
                # Transient CARLA stalls (e.g. dragging the server window
                # freezes the UE4 loop) surface as RPC timeouts. Ride them
                # out instead of dying and leaving the world in sync mode.
                consecutive_failures += 1
                logging.warning('CARLA RPC error (%d/5): %s',
                                consecutive_failures, error)
                # Self-heal: a leftover client from a previous run (or the
                # launcher world-rescue) may have flipped the world back to
                # asynchronous mode, which makes every world.tick() fail
                # instantly. Re-claim synchronous mode and carry on.
                try:
                    settings = carla_simulation.world.get_settings()
                    if not settings.synchronous_mode:
                        logging.warning('world was switched to async by another '
                                        'client; re-applying synchronous mode')
                        settings.synchronous_mode = True
                        settings.fixed_delta_seconds = args.step_length
                        carla_simulation.world.apply_settings(settings)
                except RuntimeError:
                    pass
                if consecutive_failures >= 5:
                    logging.error('CARLA unresponsive, stopping co-simulation.')
                    break
            end = time.time()
            elapsed = end - start
            if elapsed < args.step_length:
                time.sleep(args.step_length - elapsed)
    except KeyboardInterrupt:
        logging.info('Cancelled by user.')
    finally:
        logging.info('Cleaning synchronization')
        try:
            synchronization.close()
        except Exception as error:
            logging.error('Could not fully clean up synchronization: %s', error)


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
    argparser.add_argument('--sumo-lanechange-output',
                           action='store_true',
                           help='write SUMO lane-change events (gaps, reason, start/end times)')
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
    argparser.add_argument('--sync-radius',
                           default=300.0,
                           type=float,
                           help='only materialize SUMO vehicles in CARLA within this distance '
                                'of the hero/ego vehicle; 0 = materialize everything '
                                '(default: 300 m)')
    argparser.add_argument('--weave-interval',
                           default=35.0,
                           type=float,
                           help='force each PROMOTED (in-bubble) aggressive AV to attempt a '
                                'lane change on average every N seconds, on top of emergent '
                                'changes (0 disables; default: 45)')
    argparser.add_argument('--weave-radius',
                           default=150.0,
                           type=float,
                           help='aggression bubble radius around the ego: dormant session AVs '
                                'are promoted to their aggressive type (and weave-forced) only '
                                'within this distance, keeping the rest of the corridor flowing '
                                'normally (default: 150; 0 = legacy corridor-wide forcing)')
    argparser.add_argument('--weave-types',
                           default='Aggressive_car_type2,Aggressive_car_type3',
                           help='comma-separated SUMO vTypes subject to forced weaves')
    argparser.add_argument('--cutin-interval',
                           default=14.0,
                           type=float,
                           help='mean seconds between ego-directed cut-ins (an in-bubble '
                                'aggressive AV ahead in an adjacent lane is steered into '
                                'the ego lane); yields ~1-2 interactions/min after '
                                'candidate-wait overhead (0 disables)')
    argparser.add_argument('--min-ahead',
                           default=10,
                           type=int,
                           help='density keeper: keep at least this many vehicles within '
                                '300 m ahead of the ego by invisibly relocating far-behind '
                                'vehicles ahead of it (0 disables; default: 10)')
    argparser.add_argument('--global-aggression',
                           action='store_true',
                           help='debug: make ALL session 3/4 AVs aggressive corridor-wide '
                                '(promoted everywhere, never demoted) instead of only inside '
                                'the ego bubble, so surrounding lane-change behaviour can be '
                                'observed without an ego vehicle (default: bubble mode)')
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

    # Console + persistent file logging: cosim_last_run.log (overwritten on
    # every start) keeps the python-side post-mortem on disk, so an
    # unexpected shutdown can be diagnosed even after the launcher console
    # is gone. Uncaught exceptions land in it too (logging.exception below).
    # dump the python stack into cosim_fault.log on native crashes
    # (segfault/abort in the carla client library)
    import faulthandler
    _fault_stream = open(os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                      'cosim_fault.log'), 'w')
    faulthandler.enable(file=_fault_stream)

    _log_file = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                             'cosim_last_run.log')
    logging.basicConfig(
        format='%(asctime)s %(levelname)s: %(message)s',
        level=logging.DEBUG if arguments.debug else logging.INFO,
        handlers=[logging.StreamHandler(),
                  logging.FileHandler(_log_file, mode='w', encoding='utf-8')])
    logging.info('co-simulation starting: %s', vars(arguments))

    try:
        synchronization_loop(arguments)
    except Exception:
        logging.exception('co-simulation crashed with an uncaught exception')
        raise
    finally:
        logging.info('co-simulation process exiting')
