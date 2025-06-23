# Copyright (c) 2025, MIND x AI Lab, University of Louisville
# Licensed under the MIND x AI LAB INTERNAL RESEARCH RESOURCE LICENSE 1.0 (see LICENSE file for details).
# Author(s): Yan Chen <yan.chen.1@louisville.edu>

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

        # Bind vehicle or walker control struct
        if isinstance(world.player, carla.Vehicle):
            self._control: Union[carla.VehicleControl, carla.WalkerControl] = carla.VehicleControl()
            self._lights = carla.VehicleLightState.NONE
            world.player.set_light_state(self._lights)
            world.player.set_autopilot(self._autopilot_enabled)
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
        elif event.button == 4:            # 左灯
            self._toggle_light(world.player, carla.VehicleLightState.LeftBlinker)
        elif event.button == 5:            # 右灯
            self._toggle_light(world.player, carla.VehicleLightState.RightBlinker)
        elif event.button == 6:
            world.hud.help.toggle()

        if event.button == self._handbrake_idx:
            self._control.hand_brake = not self._control.hand_brake
        elif event.button == 27:
            if isinstance(self._control, carla.VehicleControl):
                self._control.gear = 1 if self._control.reverse else -1
        elif event.button == 23:
            world.camera_manager.next_sensor()

    def _toggle_light(self, vehicle: carla.Vehicle,
                      blinker: carla.VehicleLightState) -> None:
        """turn signals (still not working, under debug)"""
        POSITION = carla.VehicleLightState.Position
        curr = int(self._lights)

        if curr & int(blinker):                # 已经亮着 → 关掉
            curr &= ~int(blinker)
            # 如果左右灯都灭了，就把示廓灯也关掉
            if not curr & (int(carla.VehicleLightState.LeftBlinker) |
                           int(carla.VehicleLightState.RightBlinker)):
                curr &= ~int(POSITION)
        else:                                   # 目前没亮 → 打开
            curr |= int(blinker) | int(POSITION)

        self._lights = carla.VehicleLightState(curr)
        vehicle.set_light_state(self._lights)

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
                self._autopilot_enabled = not self._autopilot_enabled
                world.player.set_autopilot(self._autopilot_enabled)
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
