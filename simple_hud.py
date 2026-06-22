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

        # Numerical-differentiation cache for lead vehicle velocity.
        # SUMO-driven traffic in CARLA is moved by set_transform(), which does NOT
        # update the physics-tracked velocity, so vehicle.get_velocity() returns
        # zero for those actors. We estimate lead speed from position deltas instead.
        self._lead_prev_actor_id = None
        self._lead_prev_location = None
        self._lead_prev_sim_time = None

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

        # Turn-signal arrow assets (dim "always-on" baseline + bright "blink" image).
        (self.arrow_left_on, self.arrow_left_off,
         self.arrow_right_on, self.arrow_right_off,
         self.arrow_w, self.arrow_h) = self._load_turn_signal_assets(width)

        # Runtime state
        self.server_fps = 0.0
        self.frame = 0
        self.sim_time = 0.0
        self.speed_mph = 0.0

        # Turn-signal active flags — updated each tick from the vehicle's
        # actual light state, so the dashboard mirrors whatever DualControl
        # (or anything else) has set on the vehicle.
        self.left_signal_on = False
        self.right_signal_on = False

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

        # Mirror the vehicle's current turn-signal state on the HUD.
        try:
            light_state = int(world.player.get_light_state())
            self.left_signal_on = bool(
                light_state & int(carla.VehicleLightState.LeftBlinker))
            self.right_signal_on = bool(
                light_state & int(carla.VehicleLightState.RightBlinker))
        except Exception:
            self.left_signal_on = False
            self.right_signal_on = False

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

    # Front-vehicle detection thresholds.
    _FRONT_MAX_RANGE_M = 100.0   # ignore vehicles farther than this
    _FRONT_LANE_HALF_M = 1.75    # half a typical lane (~3.5 m wide)

    def _calculate_headway(self, world, ego_velocity_ms):
        """Compute lead-vehicle info for the current tick.

        Outputs:
          - headway_distance : bumper-to-bumper longitudinal gap (m). inf if no lead.
          - headway_time     : Time Headway (THW) = headway_distance / ego_speed (s).
                               inf if ego is essentially stopped, or no lead.
          - lead_velocity    : lead-vehicle speed (m/s), estimated by numerical
                               differentiation of CARLA position over sim_time.
          - front_vehicle_id : "<actor_id>:<type_id>" of the lead, or 'None'/'Error'.
        """
        try:
            ego_transform = world.player.get_transform()
            ego_location = ego_transform.location
            ego_forward = ego_transform.get_forward_vector()
            ego_right = ego_transform.get_right_vector()
            ego_half_len = world.player.bounding_box.extent.x

            vehicle_list = world.world.get_actors().filter('vehicle.*')

            min_forward = float('inf')
            front_vehicle = None

            for vehicle in vehicle_list:
                if vehicle.id == world.player.id:
                    continue

                vec_to_vehicle = vehicle.get_location() - ego_location

                forward_component = vec_to_vehicle.dot(ego_forward)
                if forward_component <= 0 or forward_component > self._FRONT_MAX_RANGE_M:
                    continue

                lateral_component = abs(vec_to_vehicle.dot(ego_right))
                if lateral_component > self._FRONT_LANE_HALF_M:
                    continue

                if forward_component < min_forward:
                    min_forward = forward_component
                    front_vehicle = vehicle

            if front_vehicle is not None:
                lead_half_len = front_vehicle.bounding_box.extent.x
                # Bumper-to-bumper longitudinal gap (clamp to 0 in case of overlap).
                self.headway_distance = max(min_forward - ego_half_len - lead_half_len, 0.0)
                self.front_vehicle_id = f"{front_vehicle.id}:{front_vehicle.type_id}"

                # Lead velocity via numerical differentiation.
                current_loc = front_vehicle.get_location()
                current_t = self.sim_time
                if (self._lead_prev_actor_id == front_vehicle.id
                        and self._lead_prev_location is not None
                        and self._lead_prev_sim_time is not None):
                    dt = current_t - self._lead_prev_sim_time
                    if dt > 1e-3:
                        dx = current_loc.x - self._lead_prev_location.x
                        dy = current_loc.y - self._lead_prev_location.y
                        dz = current_loc.z - self._lead_prev_location.z
                        self.lead_velocity = math.sqrt(dx * dx + dy * dy + dz * dz) / dt
                    # else: dt too small, keep previous lead_velocity value
                else:
                    # First sighting of this lead actor — can't differentiate yet.
                    self.lead_velocity = 0.0

                self._lead_prev_actor_id = front_vehicle.id
                self._lead_prev_location = current_loc
                self._lead_prev_sim_time = current_t

                # Time Headway = distance / ego_speed (independent of lead speed).
                if ego_velocity_ms > 0.1:
                    self.headway_time = self.headway_distance / ego_velocity_ms
                else:
                    self.headway_time = float('inf')
            else:
                self.front_vehicle_id = 'None'
                self.headway_distance = float('inf')
                self.headway_time = float('inf')
                self.lead_velocity = 0.0
                self._lead_prev_actor_id = None
                self._lead_prev_location = None
                self._lead_prev_sim_time = None
        except Exception:
            self.front_vehicle_id = 'Error'
            self.headway_distance = 0.0
            self.headway_time = 0.0
            self.lead_velocity = 0.0
            self._lead_prev_actor_id = None
            self._lead_prev_location = None
            self._lead_prev_sim_time = None

    # Notification helpers
    def notification(self, text, seconds: float = 2.0):
        self._notifications.set_text(text, seconds=seconds)

    def error(self, text):
        self._notifications.set_text(f"Error: {text}", color=(255, 0, 0))

    # ------------------------------------------------------------------
    # Rendering
    # ------------------------------------------------------------------
    # screen-space nudge for the speedometer cluster after the Model 3
    # switch; adjust by eye: +x right, +y down
    SPEEDO_NUDGE = (0, 0)

    def render(self, display: pygame.Surface):
        pos = (display.get_width() // 2 - int(self.s_w * 1.5) - 35
               + self.SPEEDO_NUDGE[0],
               display.get_height() - self.s_h + self.SPEEDO_NUDGE[1])
        self._draw_speedometer(display, pos)
        self._draw_turn_signals(display, pos)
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

    def _load_turn_signal_assets(self, width: int):
        """Load left/right arrow PNGs at a size that scales with the window.

        Returns six items:
          (left_on, left_off, right_on, right_off, w, h)
        If the PNGs are missing, returns (None, None, None, None, 0, 0) and
        :meth:`_draw_turn_signals` becomes a no-op.
        """
        # Sized smaller than the speedometer dial (about 45% of dial size).
        if width <= 1280:   size = (64, 64)
        elif width <= 1920: size = (74, 74)
        elif width <= 2560: size = (82, 82)
        else:               size = (82, 82)

        try:
            left = pygame.image.load("icon/left_arrow.png").convert_alpha()
            right = pygame.image.load("icon/right_arrow.png").convert_alpha()
        except (pygame.error, FileNotFoundError):
            return None, None, None, None, 0, 0

        left = pygame.transform.smoothscale(left, size)
        right = pygame.transform.smoothscale(right, size)

        # Dim ("baseline / signal off") variants — same image, low alpha so
        # they read as a darkened indicator that's always present on the dash.
        left_off = left.copy()
        left_off.set_alpha(55)
        right_off = right.copy()
        right_off.set_alpha(55)

        return left, left_off, right, right_off, size[0], size[1]

    def _draw_speedometer(self, display: pygame.Surface, pos: Tuple[int, int]):
        angle = -(self.speed_mph * 2.5) + 36
        pivot = (pos[0] + self.dial_img.get_width() / 2, pos[1] + self.dial_img.get_height() / 2)
        rotated = pygame.transform.rotate(self.needle_img, angle)
        rect = rotated.get_rect(center=pivot)
        display.blit(self.dial_img, pos)
        display.blit(rotated, rect.topleft)

    # ~1.25 Hz blink (400 ms half-period) feels close to a real car indicator.
    _SIGNAL_BLINK_HALF_MS = 400

    def _draw_turn_signals(self, display: pygame.Surface,
                           speedometer_pos: Tuple[int, int]) -> None:
        """Dashboard-style turn-signal indicators flanking the speedometer.

        Always draws both arrows: dim when off, bright + blinking when on.
        """
        if self.arrow_left_on is None:
            return

        blink_on = (pygame.time.get_ticks() // self._SIGNAL_BLINK_HALF_MS) % 2 == 0

        # Vertically centre with the dial; sit a small gap to either side.
        gap = 24
        sig_y = speedometer_pos[1] + (self.s_h - self.arrow_h) // 2
        left_x = speedometer_pos[0] - self.arrow_w - gap
        right_x = speedometer_pos[0] + self.dial_img.get_width() + gap

        # Left arrow
        if self.left_signal_on and blink_on:
            display.blit(self.arrow_left_on, (left_x, sig_y))
        else:
            display.blit(self.arrow_left_off, (left_x, sig_y))

        # Right arrow
        if self.right_signal_on and blink_on:
            display.blit(self.arrow_right_on, (right_x, sig_y))
        else:
            display.blit(self.arrow_right_off, (right_x, sig_y))

