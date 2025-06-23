# Copyright (c) 2025, MIND x AI Lab, University of Louisville
# Licensed under the MIND x AI LAB INTERNAL RESEARCH RESOURCE LICENSE 1.0 (see LICENSE file for details).
# Author(s): Yan Chen <yan.chen.1@louisville.edu>


import math
import pygame
from agents.navigation.global_route_planner import (
    GlobalRoutePlanner)
from agents.navigation.global_route_planner_dao import (GlobalRoutePlannerDAO)

__all__ = ["Minimap", "MinimapSprite"]


class Minimap:
    """Render a simple top‑down minimap of the current CARLA map.

    Parameters
    ----------
    world : World
        Your custom World wrapper that contains ``world.world`` as the actual
        ``carla.World`` instance.
    width, height : int, optional
        Pixel size of the minimap surface.
    margin : int, optional
        Distance (pixels) from the chosen screen corner.
    """

    def __init__(self, world, width: int = 260, height: int = 130, margin: int = 10):
        self.world = world
        self.minimap_width = width
        self.minimap_height = height
        self.margin = margin

        self.cached_background = None
        self.min_x = None
        self.min_y = None
        self.scale = None

        self._compute_background()

        self._planner = None  # 全局 A* 路径规划器
        self._route_pixels = []  # 已转换为像素坐标的路径

    # ------------------------------------------------------------------
    # internal helpers
    # ------------------------------------------------------------------
    def _compute_background(self):
        """Sample waypoints and draw a static road network background."""
        carla_map = self.world.world.get_map()
        waypoints = carla_map.generate_waypoints(2.0)  # 2‑metre spacing

        xs = [wp.transform.location.x for wp in waypoints]
        ys = [wp.transform.location.y for wp in waypoints]
        self.min_x, max_x = min(xs), max(xs)
        self.min_y, max_y = min(ys), max(ys)

        # choose a uniform scaling factor that fits both axes
        self.scale = min(self.minimap_width / (max_x - self.min_x),
                         self.minimap_height / (max_y - self.min_y))



        def world_to_minimap(loc):
            map_x = (loc.x - self.min_x) * self.scale
            map_y = self.minimap_height - (loc.y - self.min_y) * self.scale
            return int(map_x), int(map_y)

        bg = pygame.Surface((self.minimap_width, self.minimap_height))
        bg.fill((50, 50, 50))  # asphalt‑grey background

        road_colour = (200, 200, 200)
        for wp in waypoints:
            start = self._world_to_minimap(wp.transform.location)
            nxt = wp.next(2.0)
            if nxt:
                end = self._world_to_minimap(nxt[0].transform.location)
                pygame.draw.line(bg, road_colour, start, end, 1)


        # 判断一个点是否位于地图边缘附近（外圈）
        def is_outer(loc):
            return (-25 <= loc.y <= -5 or
                    237 <= loc.y <= 255 or
                    -400 <= loc.x <= -330 or
                    650 <= loc.x
                    )


        for wp in waypoints:
            start = world_to_minimap(wp.transform.location)
            next_wps = wp.next(2.0)
            if next_wps:
                end = world_to_minimap(next_wps[0].transform.location)
                if is_outer(wp.transform.location) or is_outer(next_wps[0].transform.location):
                    line_color = (255, 255, 0)  # route color: yellow
                else:
                    line_color = road_colour
                pygame.draw.line(bg, line_color, start, end, 1)

        self.cached_background = bg

    def set_destination(self, dest_loc: 'carla.Location'):
        """
        以当前车辆位置为起点，dest_loc 为终点，计算最短路径并转换为像素坐标。
        该方法调用一次即可；若目的地变化，再次调用会覆盖旧路径。
        """
        origin = self.world.player.get_location()
        carla_map = self.world.world.get_map()

        if self._planner is None:  # 首次创建
            resolution = 2.0  # 取样间隔 (m)
            dao = GlobalRoutePlannerDAO(carla_map, resolution)
            self._planner = GlobalRoutePlanner(dao,  # ★ 同时传递 resolution
                                               resolution)
            # 仅旧版 (<0.9.15) 需要 setup()
            if hasattr(self._planner, "setup"):
                self._planner.setup()

        route = self._planner.trace_route(origin, dest_loc)  # [(Waypoint, RoadOption), …]

        # 仅保存像素坐标，方便后续绘制
        self._route_pixels = [
            self._world_to_minimap(wp.transform.location) for wp, _ in route
        ]

    def _world_to_minimap(self, loc):
        """Convert CARLA world coordinates to minimap pixel coordinates."""
        x_px = (loc.x - self.min_x) * self.scale
        y_px = self.minimap_height - (loc.y - self.min_y) * self.scale
        return int(x_px), int(y_px)

    # ------------------------------------------------------------------
    # public API
    # ------------------------------------------------------------------
    def get_surface(self, player):
        """Return a pygame.Surface with the vehicle marker drawn."""
        surf = self.cached_background.copy()

        # Vehicle triangle marker
        tr = player.get_transform()
        pos = self._world_to_minimap(tr.location)

        # draw route (yellow)
        if len(self._route_pixels) > 1:
            pygame.draw.lines(surf, (255, 255, 0), False,
                              self._route_pixels, width=3)

        # draw ego vehicle (red triangle)
        yaw_rad = math.radians(tr.rotation.yaw)
        size = 5  # marker half‑length in pixels
        p1 = (pos[0] + size * math.cos(yaw_rad), pos[1] - size * math.sin(yaw_rad))
        p2 = (pos[0] + size * math.cos(yaw_rad + 2.5), pos[1] - size * math.sin(yaw_rad + 2.5))
        p3 = (pos[0] + size * math.cos(yaw_rad - 2.5), pos[1] - size * math.sin(yaw_rad - 2.5))
        pygame.draw.polygon(surf, (255, 0, 0), [p1, p2, p3])


        # Flip Y so north is up
        return pygame.transform.flip(surf, False, True)


class MinimapSprite(pygame.sprite.Sprite):
    """Pygame sprite wrapper so the minimap can be used in a LayeredUpdates group."""

    def __init__(self, minimap: Minimap, player, align: str = "bottomright"):
        super().__init__()
        self.minimap = minimap
        self.player = player

        self.image = self.minimap.get_surface(self.player)
        self.rect = self.image.get_rect()

        screen = pygame.display.get_surface()
        if align == "bottomright":
            self.rect.bottomright = (screen.get_width() - self.minimap.margin - 1700,
                                     screen.get_height() - self.minimap.margin)
        elif align == "topleft":
            self.rect.topleft = (self.minimap.margin, self.minimap.margin)
        else:
            # default centre
            self.rect.center = screen.get_rect().center

    def update(self):
        self.image = self.minimap.get_surface(self.player)
