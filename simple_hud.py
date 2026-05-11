"""
Welcome to CARLA manual control.

Use ARROWS or WASD keys for control.

    right pedal  : throttle
    middle pedal : brake
    button X     : hand brake
    button
"""

import os, pathlib, sys
import math
import datetime
from typing import Tuple

import pygame
import carla

CARLA_ROOT = pathlib.Path(__file__).resolve().parents[2]  # WindowsNoEditor
AGENT_DIR  = CARLA_ROOT / 'PythonAPI' / 'examples'



# ---------------------------------------------------------------------------
# Helper classes (pure pygame, no CARLA dependency)
# ---------------------------------------------------------------------------

class FadingText:
    """Timed fading text overlay."""

    def __init__(self, font: pygame.font.Font, dim: Tuple[int, int], pos: Tuple[int, int]):
        self.font = font
        self.dim = dim
        self.pos = pos
        self.seconds_left = 0.0
        self.surface = pygame.Surface(dim)

    def set_text(self, text: str, color=(255, 255, 255), seconds: float = 2.0):
        self.surface = pygame.Surface(self.dim)
        self.surface.fill((0, 0, 0, 0))
        txt = self.font.render(text, True, color)
        rect = txt.get_rect(center=(self.dim[0] // 2, self.dim[1] // 2))
        self.surface.blit(txt, rect)
        self.seconds_left = seconds

    def tick(self, clock: pygame.time.Clock):
        self.seconds_left = max(0.0, self.seconds_left - clock.get_time() * 1e-3)
        self.surface.set_alpha(int(500 * self.seconds_left))

    def render(self, display: pygame.Surface):
        display.blit(self.surface, self.pos)


class HelpText:
    """Toggleable help overlay built from module docstring."""

    def __init__(self, font: pygame.font.Font, width: int, height: int):
        lines = (__doc__ or "CARLA Manual Control").split("\n")
        self.dim = (680, len(lines) * 22 + 12)
        self.pos = (0.5 * width - 0.5 * self.dim[0], max(0, 0.5 * height - 0.5 * self.dim[1]))
        self.surface = pygame.Surface(self.dim)
        self.surface.fill((0, 0, 0, 0))
        for i, line in enumerate(lines):
            txt = font.render(line, True, (255, 255, 255))
            self.surface.blit(txt, (22, i * 22))
        self.surface.set_alpha(220)
        self._visible = False

    def toggle(self):
        self._visible = not self._visible

    def render(self, display: pygame.Surface):
        if self._visible:
            display.blit(self.surface, self.pos)


# ---------------------------------------------------------------------------
# HUD main class
# ---------------------------------------------------------------------------

class HUD:
    """Minimal in‑game heads‑up display (speed‑meter + notifications)."""

    def __init__(self, width: int, height: int, logger=None):
        self.dim = (width, height)
        self.logger = logger
        self.lane_invasion_flag = 0
        self.collision_flag = 0
        self.long_acc_mps2 = 0.0  # 车辆纵向加速度
        self.lat_acc_mps2 = 0.0  # 车辆横向加速度
        self.lane_id = 0  # 车道 ID, 左侧为负右侧为正，中轴为0
        self.finished_crossings = 0     # 记录车辆通过终点线的次数
        self.prev_in_finish_zone = False  # 记录上一次是否在终点区域

        # New fields from reference logger
        self.angular_velocity = 0.0
        self.distance_traveled = 0.0
        self.latitude = 0.0
        self.longitude = 0.0
        self.last_collision_actor = 'None'
        self.last_collision_impulse = 'None'
        self.last_lane_invasion_type = 'None'
        self.last_lane_invasion_color = 'None'
        self.front_vehicle_id = 'None'
        self.headway_distance = 0.0
        self.headway_time = 0.0
        self.lead_velocity = 0.0
        self.distance_to_left_edge = 0.0
        self.distance_to_right_edge = 0.0
        self.road_id = 0

        # Fonts
        font_ui = pygame.font.Font(pygame.font.get_default_font(), 20)
        font_big = pygame.font.Font(pygame.font.get_default_font(), 40)
        mono_name = next((f for f in pygame.font.get_fonts() if ("courier" if os.name == "nt" else "mono") in f), None)
        mono = pygame.font.match_font(mono_name or "ubuntumono")
        self._font_mono = pygame.font.Font(mono, 9 if os.name == "nt" else 14)

        # Notifications
        self._notifications = FadingText(font_ui, (width, 40), (0, height - 40))
        self._center_notifications = FadingText(font_big, (width, 400), (0, (height - 400) // 2))

        self.help = HelpText(pygame.font.Font(mono, 24), width, height)
        self._server_clock = pygame.time.Clock()

        # Speed‑meter assets
        self.dial_img, self.needle_img, self.s_w, self.s_h = self._load_speed_assets(width)

        # Runtime state
        self.server_fps = 0.0
        self.frame = 0
        self.sim_time = 0.0
        self.speed_mph = 0.0

    # ------------------------------------------------------------------
    # Public API
    # ------------------------------------------------------------------
    def on_world_tick(self, timestamp: carla.Timestamp):
        self._server_clock.tick()
        self.server_fps = self._server_clock.get_fps()
        self.frame = timestamp.frame
        self.sim_time = timestamp.elapsed_seconds

    def tick(self, world, clock):
        self._notifications.tick(clock)
        self._center_notifications.tick(clock)
        now = datetime.datetime.now()

        vel = world.player.get_velocity()
        self.speed_mph = 2.237 * math.sqrt(vel.x ** 2 + vel.y ** 2 + vel.z ** 2)
        velocity_ms = math.sqrt(vel.x ** 2 + vel.y ** 2 + vel.z ** 2)  # velocity in m/s

        # Angular velocity
        ang_vel = world.player.get_angular_velocity()
        self.angular_velocity = math.sqrt(ang_vel.x ** 2 + ang_vel.y ** 2 + ang_vel.z ** 2)

        # Distance traveled (cumulative)
        delta_time = clock.get_time() * 1e-3  # convert ms to seconds
        self.distance_traveled += velocity_ms * delta_time

        acc_vec = world.player.get_acceleration()  # 世界坐标系
        t = world.player.get_transform()
        forward = world.player.get_transform().get_forward_vector()
        right = world.player.get_transform().get_right_vector()

        # GPS coordinates
        if hasattr(world, 'gnss_sensor') and world.gnss_sensor:
            gnss_data = world.gnss_sensor.lat_lon
            self.latitude = gnss_data[0]
            self.longitude = gnss_data[1]
        else:
            # Fallback: convert location to geolocation
            map_obj = world.world.get_map()
            geo_location = map_obj.transform_to_geolocation(t.location)
            self.latitude = geo_location.latitude
            self.longitude = geo_location.longitude

        # 新增：检测车辆是否经过终点线
        # 终点线定义为 x 接近 -18 且 y 在235到250之间（根据实际情况设定容差）
        tol = 1.0  # x方向容差
        in_finish_zone = (abs(t.location.x + 18) < tol) and (230 <= t.location.y <= 260)
        if in_finish_zone and not self.prev_in_finish_zone:
            self.finished_crossings += 1
            print(f"Crossing count: {self.finished_crossings}")
            if self.finished_crossings == 2:
                # 调用屏幕中央的 fading text 显示完成提示
                self._center_notifications.set_text("You have finished this trial!", seconds=5.0)
        # 始终更新检测状态
        self.prev_in_finish_zone = in_finish_zone

        self.long_acc_mps2 = (acc_vec.x * forward.x + acc_vec.y * forward.y + acc_vec.z * forward.z)
        self.lat_acc_mps2 = -(acc_vec.x * right.x + acc_vec.y * right.y + acc_vec.z * right.z)  # 左正右负

        # ---------- 车道 ID 和距离边缘距离 ----------
        loc = world.player.get_location()
        wp = world.world.get_map().get_waypoint(
            loc, project_to_road=True, lane_type=carla.LaneType.Driving)

        if wp:
            self.lane_id = wp.lane_id
            self.road_id = wp.road_id

            # Calculate distance to lane edges
            vec_to_ego = loc - wp.transform.location
            lateral_offset = vec_to_ego.dot(wp.transform.get_right_vector())
            lane_half = wp.lane_width * 0.5
            sign = 1 if wp.lane_id > 0 else -1
            self.distance_to_right_edge = lane_half - sign * lateral_offset
            self.distance_to_left_edge = lane_half + sign * lateral_offset
        else:
            self.lane_id = 0
            self.road_id = 0
            self.distance_to_right_edge = 0.0
            self.distance_to_left_edge = 0.0

        # ---------- Headway calculation ----------
        self._calculate_headway(world, velocity_ms)

        if self.logger:
            ctl = world.player.get_control()
            time = now.strftime("%Y%m%d_%H%M%S_%f")[:-3]
            self.logger.log(
                time, self.frame, self.sim_time, self.speed_mph, self.long_acc_mps2, self.lat_acc_mps2,
                getattr(ctl, "throttle", 0.0), getattr(ctl, "steer", 0.0),
                getattr(ctl, "brake", 0.0), getattr(ctl, "gear", 0),
                loc.x, loc.y, self.lane_invasion_flag, self.collision_flag, self.lane_id,
                # New fields
                self.angular_velocity, self.distance_traveled, self.latitude, self.longitude,
                self.last_collision_actor, self.last_collision_impulse,
                self.last_lane_invasion_type, self.last_lane_invasion_color,
                self.front_vehicle_id, self.headway_distance, self.headway_time, self.lead_velocity,
                self.distance_to_left_edge, self.distance_to_right_edge, self.road_id,
                getattr(ctl, "reverse", False)
            )

            self.lane_invasion_flag = 0           # ★复位
            self.collision_flag = 0

    def _calculate_headway(self, world, ego_velocity_ms):
        """Calculate headway distance and time to front vehicle"""
        try:
            ego_transform = world.player.get_transform()
            ego_location = ego_transform.location
            ego_forward = ego_transform.get_forward_vector()

            # Get all vehicles
            vehicle_list = world.world.get_actors().filter('vehicle.*')

            min_distance = float('inf')
            front_vehicle = None

            for vehicle in vehicle_list:
                if vehicle.id == world.player.id:
                    continue

                # Vector from ego to other vehicle
                target_location = vehicle.get_location()
                vec_to_vehicle = target_location - ego_location
                distance = vec_to_vehicle.length()

                # Check if vehicle is in front (dot product > 0)
                forward_component = vec_to_vehicle.dot(ego_forward)

                if forward_component > 0 and distance < min_distance:
                    # Additional check: is it in the same lane or close enough?
                    lateral_component = abs(vec_to_vehicle.dot(ego_transform.get_right_vector()))
                    if lateral_component < 3.5:  # within reasonable lane width
                        min_distance = distance
                        front_vehicle = vehicle

            if front_vehicle:
                self.front_vehicle_id = front_vehicle.type_id
                self.headway_distance = min_distance

                # Calculate lead vehicle velocity
                lead_vel = front_vehicle.get_velocity()
                self.lead_velocity = math.sqrt(lead_vel.x ** 2 + lead_vel.y ** 2 + lead_vel.z ** 2)

                # Calculate headway time
                relative_velocity = ego_velocity_ms - self.lead_velocity
                if relative_velocity > 0.1:  # approaching
                    self.headway_time = self.headway_distance / relative_velocity
                else:
                    self.headway_time = float('inf')
            else:
                self.front_vehicle_id = 'None'
                self.headway_distance = float('inf')
                self.headway_time = float('inf')
                self.lead_velocity = 0.0
        except Exception as e:
            # Fallback values if calculation fails
            self.front_vehicle_id = 'Error'
            self.headway_distance = 0.0
            self.headway_time = 0.0
            self.lead_velocity = 0.0

    # Notification helpers
    def notification(self, text, seconds: float = 2.0):
        self._notifications.set_text(text, seconds=seconds)

    def error(self, text):
        self._notifications.set_text(f"Error: {text}", color=(255, 0, 0))

    # ------------------------------------------------------------------
    # Rendering
    # ------------------------------------------------------------------
    def render(self, display: pygame.Surface):
        pos = (display.get_width() // 2 - int(self.s_w * 1.5) - 35,
               display.get_height() - self.s_h)
        self._draw_speedometer(display, pos)
        self._notifications.render(display)
        self._center_notifications.render(display)
        self.help.render(display)

    # ------------------------------------------------------------------
    # Internal helpers
    # ------------------------------------------------------------------
    def _load_speed_assets(self, width: int):
        dial = pygame.image.load("icon/speedmeter_mph.png")
        needle = pygame.image.load("icon/needle.png")
        if width <= 1280:   size = (140, 140)
        elif width <= 1920: size = (160, 160)
        elif width <= 2560: size = (180, 180)
        else:               size = (180, 180)
        dial = pygame.transform.scale(dial, size)
        needle = pygame.transform.scale(needle, size)
        return dial, needle, size[0], size[1]

    def _draw_speedometer(self, display: pygame.Surface, pos: Tuple[int, int]):
        angle = -(self.speed_mph * 2.5) + 36
        pivot = (pos[0] + self.dial_img.get_width() / 2, pos[1] + self.dial_img.get_height() / 2)
        rotated = pygame.transform.rotate(self.needle_img, angle)
        rect = rotated.get_rect(center=pivot)
        display.blit(self.dial_img, pos)
        display.blit(rotated, rect.topleft)

