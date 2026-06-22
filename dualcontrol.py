from __future__ import print_function

"""High‑level driver input handler for CARLA.

`DualControl` wraps keyboard *and* Logitech G29 steering‑wheel inputs into a
single interface.  Instantiate it with the running `World` instance, then call
`parse_events(world, clock)` every frame.  When the function returns `True`,
quit the game‑loop gracefully.
"""

import math
import sys
from typing import Union
import os

os.environ["SDL_JOYSTICK_ALLOW_BACKGROUND_EVENTS"] = "1"   # ② 新增
import carla
import pygame

# ---------------------------------------------------------------------------
# ConfigParser shim (Py2 ↔ Py3)
# ---------------------------------------------------------------------------
if sys.version_info >= (3, 0):
    from configparser import ConfigParser  # type: ignore
else:  # pragma: no cover – legacy Python
    from ConfigParser import RawConfigParser as ConfigParser  # type: ignore

# Key constants
from pygame.locals import (
    KMOD_CTRL, KMOD_SHIFT, K_0, K_9, K_BACKQUOTE, K_BACKSPACE, K_COMMA,
    K_DOWN, K_ESCAPE, K_F1, K_LEFT, K_PERIOD, K_RIGHT, K_SLASH, K_SPACE,
    K_TAB, K_UP, K_a, K_c, K_d, K_h, K_m, K_p, K_q, K_r, K_s, K_w,
)

__all__ = ["DualControl"]


class DualControl:
    """Keyboard + Logitech G29 steering‑wheel controller."""

    def __init__(self, world, start_in_autopilot: bool = False):
        self._autopilot_enabled = start_in_autopilot
        self._steer_cache = 0.0
        self._tm_safe = None  # cached: is the map's road network TM-safe (connected)?

        # Bind vehicle or walker control struct
        if isinstance(world.player, carla.Vehicle):
            self._control: Union[carla.VehicleControl, carla.WalkerControl] = carla.VehicleControl()
            # Enable hand brake by default at startup
            self._control.hand_brake = True
            self._lights = carla.VehicleLightState.NONE
            world.player.set_light_state(self._lights)
            # Guarded: on a disconnected road network Traffic Manager crashes the
            # server (px!=0), so verify connectivity before enabling autopilot.
            self._autopilot_enabled = self._set_autopilot(world, self._autopilot_enabled)
        elif isinstance(world.player, carla.Walker):
            self._control = carla.WalkerControl()
            self._autopilot_enabled = False
            self._rotation = world.player.get_transform().rotation
        else:
            raise NotImplementedError("Unsupported actor type for DualControl")

        world.hud.notification("Press 'H' or '?' for help.", seconds=4.0)

        # ------------------------------------------------------------------
        # Logitech G29 initialisation
        # ------------------------------------------------------------------
        pygame.joystick.init()
        if pygame.joystick.get_count() > 1:
            raise ValueError("Please connect exactly one joystick / wheel.")
        self._joystick = pygame.joystick.Joystick(0)
        self._joystick.init()

        cfg = ConfigParser()
        cfg.read("wheel_config.ini")
        section = "G29 Racing Wheel"
        self._steer_idx = int(cfg.get(section, "steering_wheel"))
        self._throttle_idx = int(cfg.get(section, "throttle"))
        self._brake_idx = int(cfg.get(section, "brake"))
        self._handbrake_idx = int(cfg.get(section, "handbrake"))

    # ------------------------------------------------------------------
    # Autopilot safety guard
    # ------------------------------------------------------------------
    @staticmethod
    def _road_network_connected(player) -> bool:
        """Return True only if the map's road network is a single connected piece.

        ``vehicle.set_autopilot(True)`` hands the car to the Traffic Manager,
        which builds an in-memory graph of the WHOLE road network the moment the
        first vehicle registers.  If the OpenDRIVE network is split into
        disconnected components (common with hand-edited RoadRunner maps), that
        build dereferences a null ``shared_ptr`` and the **server** aborts with
        ``Assertion failed: px != 0`` -- something a Python ``try/except`` can
        never catch.  We replicate CARLA's topology graph here and refuse
        autopilot when it is disconnected, instead of crashing the simulator.
        """
        try:
            topo = player.get_world().get_map().get_topology()
        except Exception:  # noqa: BLE001
            return False
        if not topo:
            return False
        parent = {}

        def find(x):
            parent.setdefault(x, x)
            root = x
            while parent[root] != root:
                root = parent[root]
            while parent[x] != root:
                parent[x], x = root, parent[x]
            return root

        nodes = set()
        for a, b in topo:
            na = (a.road_id, a.section_id, a.lane_id)
            nb = (b.road_id, b.section_id, b.lane_id)
            ra, rb = find(na), find(nb)
            if ra != rb:
                parent[ra] = rb
            nodes.add(na)
            nodes.add(nb)
        if not nodes:
            return False
        return len({find(n) for n in nodes}) <= 1

    def _set_autopilot(self, world, enable: bool) -> bool:
        """Toggle autopilot safely; return the state actually applied.

        On a disconnected road network the Traffic Manager crashes the server
        (px!=0) the instant it is touched -- and that includes
        ``set_autopilot(False)``, because *disabling* still looks the vehicle up
        in the TM's (broken) in-memory road graph.  So on an unsafe map we do
        NOT call ``set_autopilot`` at all, neither True nor False; the vehicle
        simply stays in manual control.  Official maps (e.g. Town01) are always
        a single connected component, so this guard never triggers there.
        """
        if self._tm_safe is None:
            self._tm_safe = self._road_network_connected(world.player)
        if not self._tm_safe:
            if enable:
                msg = ("Autopilot unavailable: this map's road network is split "
                       "into disconnected parts (Traffic Manager unsupported).")
                try:
                    world.hud.notification(msg, seconds=5.0)
                except Exception:  # noqa: BLE001
                    pass
                print("[autopilot] WARNING: " + msg)
            return False  # never touch the TM on a disconnected map
        world.player.set_autopilot(enable)
        return enable

    # ------------------------------------------------------------------
    # Public API
    # ------------------------------------------------------------------
    def parse_events(self, world, clock):
        """Process pygame events; return *True* if the user wants to quit."""
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                return True
            if event.type == pygame.JOYBUTTONDOWN:
                self._handle_wheel_buttons(event, world)
            if event.type == pygame.KEYUP:
                if self._handle_key_up(event, world):
                    return True

        if not self._autopilot_enabled:
            if isinstance(self._control, carla.VehicleControl):
                self._parse_vehicle_keys(pygame.key.get_pressed(), clock.get_time())
                self._parse_vehicle_wheel()
                self._control.reverse = self._control.gear < 0
            elif isinstance(self._control, carla.WalkerControl):
                self._parse_walker_keys(pygame.key.get_pressed(), clock.get_time())
            world.player.apply_control(self._control)
        return False

    # ------------------------------------------------------------------
    # Internal helpers – input handling
    # ------------------------------------------------------------------
    def _handle_wheel_buttons(self, event, world):
        if event.button == 0:
            world.switch_vehicle_model()

        elif event.button == 2:
            world.camera_manager.toggle_camera()
        elif event.button == 3:
            world.next_weather()
        elif event.button == 5:            # 左转向灯
            self._toggle_light(world, carla.VehicleLightState.LeftBlinker, "Left")
        elif event.button == 4:            # 右转向灯
            self._toggle_light(world, carla.VehicleLightState.RightBlinker, "Right")
        elif event.button == 6:
            world.hud.help.toggle()

        if event.button == self._handbrake_idx:
            self._control.hand_brake = not self._control.hand_brake
        elif event.button == 27:
            if isinstance(self._control, carla.VehicleControl):
                self._control.gear = 1 if self._control.reverse else -1
        elif event.button == 23:
            world.camera_manager.next_sensor()


    def _toggle_light(self, world,
                      blinker: carla.VehicleLightState,
                      side_label: str) -> None:
        """Toggle one turn signal.

        Reads the vehicle's current light state directly (instead of the
        cached ``self._lights``) so a respawn or ``switch_vehicle_model()``
        doesn't leave the cache stale and break toggling. The driver feedback
        is rendered by HUD as a dashboard arrow icon (see simple_hud.py).

        Only the requested blinker bit is touched — Position, LowBeam, Brake,
        etc. are left exactly as they were so turning a signal on doesn't
        light up unrelated lamps.
        """
        del side_label  # accepted for call-site clarity; HUD reads state directly
        vehicle = world.player

        curr = int(vehicle.get_light_state())
        curr ^= int(blinker)  # flip just the blinker bit

        new_state = carla.VehicleLightState(curr)
        self._lights = new_state
        vehicle.set_light_state(new_state)

    def _handle_key_up(self, event, world):
        key = event.key
        if self._is_quit_shortcut(key):
            return True
        if key == K_BACKSPACE:
            world.restart()
        elif key == K_F1:
            world.hud.toggle_info()
        elif key == K_h or (key == K_SLASH and pygame.key.get_mods() & KMOD_SHIFT):
            world.hud.help.toggle()
        elif key == K_TAB:
            world.camera_manager.toggle_camera()
        elif key == K_c and pygame.key.get_mods() & KMOD_SHIFT:
            world.next_weather(reverse=True)
        elif key == K_c:
            world.next_weather()
        elif key == K_BACKQUOTE:
            world.camera_manager.next_sensor()
        elif K_0 < key <= K_9:
            world.camera_manager.set_sensor(key - 1 - K_0)
        elif key == K_r:
            world.camera_manager.toggle_recording()
        elif isinstance(self._control, carla.VehicleControl):
            if key == K_q:
                self._control.gear = 1 if self._control.reverse else -1
            elif key == K_m:
                self._control.manual_gear_shift = not self._control.manual_gear_shift
                self._control.gear = world.player.get_control().gear
                world.hud.notification("%s Transmission" % ("Manual" if self._control.manual_gear_shift else "Automatic"))
            elif self._control.manual_gear_shift and key == K_COMMA:
                self._control.gear = max(-1, self._control.gear - 1)
            elif self._control.manual_gear_shift and key == K_PERIOD:
                self._control.gear += 1
            elif key == K_p:
                self._autopilot_enabled = self._set_autopilot(world, not self._autopilot_enabled)
                world.hud.notification("Autopilot %s" % ("On" if self._autopilot_enabled else "Off"))
        return False

    # Vehicle keyboard controls
    def _parse_vehicle_keys(self, keys, ms):
        self._control.throttle = 1.0 if keys[K_UP] or keys[K_w] else 0.0
        steer_inc = 5e-4 * ms
        if keys[K_LEFT] or keys[K_a]:
            self._steer_cache -= steer_inc
        elif keys[K_RIGHT] or keys[K_d]:
            self._steer_cache += steer_inc
        else:
            self._steer_cache = 0.0
        self._steer_cache = max(-0.7, min(0.7, self._steer_cache))
        self._control.steer = round(self._steer_cache, 1)
        self._control.brake = 1.0 if keys[K_DOWN] or keys[K_s] else 0.0

    # Logitech wheel axis parsing
    def _parse_vehicle_wheel(self):
        axes = [self._joystick.get_axis(i) for i in range(self._joystick.get_numaxes())]
        K1, K2 = 0.5, 0.5
        self._control.steer = K1 * math.tan(1.1 * axes[self._steer_idx])

        x = axes[self._throttle_idx]
        if self._control.brake > 0:
            self._control.throttle = 0
        else:
            throttle = 0.25 * x ** 3 + 0.75
            self._control.throttle = min(max(throttle, 0.0), 1.0)

        brake = K2 + axes[self._brake_idx]
        self._control.brake = min(max(brake, 0.0), 1.0)

    # Walker controls (rarely used)
    def _parse_walker_keys(self, keys, ms):
        self._control.speed = 0.0 if (keys[K_DOWN] or keys[K_s]) else self._control.speed
        if keys[K_LEFT] or keys[K_a]:
            self._control.speed = 0.01
            self._rotation.yaw -= 0.08 * ms
        if keys[K_RIGHT] or keys[K_d]:
            self._control.speed = 0.01
            self._rotation.yaw += 0.08 * ms
        if keys[K_UP] or keys[K_w]:
            self._control.speed = 5.556 if pygame.key.get_mods() & KMOD_SHIFT else 2.778
        self._control.jump = keys[K_SPACE]
        self._rotation.yaw = round(self._rotation.yaw, 1)
        self._control.direction = self._rotation.get_forward_vector()

    # Misc helpers
    @staticmethod
    def _is_quit_shortcut(key):
        return key == K_ESCAPE or (key == K_q and pygame.key.get_mods() & KMOD_CTRL)
