"""Navigation-style minimap (rewritten 2026-06-12).

The old minimap squeezed the whole 3 km highway into a 260x130 box, which
made it unreadable. This version works like real car navigation:

  * FIXED scale (``SCALE_PX_PER_M``) instead of fit-to-map,
  * the view FOLLOWS the ego vehicle,
  * HEADING-UP: the map rotates so the ego always points up,
  * the ego marker sits at a fixed anchor (lower third), showing mostly
    the road ahead.

Tunables are module constants below. Public API is unchanged:
    Minimap(world), set_destination(), set_route(), get_surface(player)
"""
import math

import numpy as np
import pygame
from agents.navigation.global_route_planner import (
    GlobalRoutePlanner)
try:
    # pre-0.9.12 agents API
    from agents.navigation.global_route_planner_dao import (GlobalRoutePlannerDAO)
except ImportError:
    # 0.9.12+ : GlobalRoutePlanner(map, resolution) directly, no DAO
    GlobalRoutePlannerDAO = None

__all__ = ["Minimap", "MinimapSprite"]

# ----------------------------- tuning knobs ------------------------------ #
MINIMAP_SIZE = 240        # widget is square, this many pixels per side
SCALE_PX_PER_M = 0.5      # fixed zoom: 1.2 px per metre (~165 m visible ahead)
EGO_ANCHOR_Y = 0.70       # ego marker at 70 % of widget height (more road ahead)
MINIMAP_OFFSET_X = 1700   # same right-side offset the old layout used
ROAD_COLOR = (200, 200, 200)
ROUTE_COLOR = (255, 220, 0)
BG_COLOR = (45, 45, 45)
EGO_COLOR = (255, 60, 60)


class Minimap:
    """Ego-centred, heading-up minimap with a fixed scale."""

    def __init__(self, world, width: int = MINIMAP_SIZE, height: int = MINIMAP_SIZE,
                 margin: int = 10):
        self.world = world
        self.minimap_width = width
        self.minimap_height = height
        self.margin = margin
        self.scale = SCALE_PX_PER_M

        # road network as world-space segments (numpy, computed once)
        self._seg_a = None
        self._seg_b = None
        self._collect_road_segments()

        self._planner = None
        self._route_world = None   # numpy (N, 2) world coords of the route

        # reusable surface
        self._surface = pygame.Surface((width, height))

    # ------------------------------------------------------------------ #
    def _collect_road_segments(self):
        carla_map = self.world.world.get_map()
        waypoints = carla_map.generate_waypoints(2.0)
        a, b = [], []
        for wp in waypoints:
            nxt = wp.next(2.0)
            if nxt:
                a.append((wp.transform.location.x, wp.transform.location.y))
                b.append((nxt[0].transform.location.x, nxt[0].transform.location.y))
        self._seg_a = np.asarray(a, dtype=np.float32)
        self._seg_b = np.asarray(b, dtype=np.float32)

    def _ensure_planner(self):
        if self._planner is None:
            resolution = 2.0
            carla_map = self.world.world.get_map()
            if GlobalRoutePlannerDAO is not None:
                dao = GlobalRoutePlannerDAO(carla_map, resolution)
                self._planner = GlobalRoutePlanner(dao, resolution)
            else:
                self._planner = GlobalRoutePlanner(carla_map, resolution)
            if hasattr(self._planner, "setup"):
                self._planner.setup()

    def _trace_segment(self, a_loc, b_loc):
        """Trace a route segment, returning a list of (x, y) WORLD coords."""
        carla_map = self.world.world.get_map()
        a_wp = carla_map.get_waypoint(a_loc)
        b_wp = carla_map.get_waypoint(b_loc)
        if a_wp is None or b_wp is None:
            return None
        self._ensure_planner()
        route = self._planner.trace_route(a_wp.transform.location,
                                          b_wp.transform.location)
        return [(wp.transform.location.x, wp.transform.location.y)
                for wp, _ in route]

    def set_destination(self, dest_loc):
        origin = self.world.player.get_location()
        seg = self._trace_segment(origin, dest_loc)
        if seg is None:
            self._route_world = None
            print("WARNING: minimap route disabled: origin or destination "
                  "is not on a driving lane.")
            return False
        self._route_world = np.asarray(seg, dtype=np.float32)
        return True

    def set_route(self, dest_loc, waypoints):
        origin = self.world.player.get_location()
        points = [origin] + list(waypoints) + [dest_loc]
        all_points = []
        for i in range(len(points) - 1):
            seg = self._trace_segment(points[i], points[i + 1])
            if seg is None:
                print(f"WARNING: minimap route segment {i} disabled "
                      f"(origin or endpoint not on a driving lane).")
                continue
            all_points.extend(seg)
        if not all_points:
            self._route_world = None
            return False
        self._route_world = np.asarray(all_points, dtype=np.float32)
        return True

    # ------------------------------------------------------------------ #
    def _world_to_screen(self, pts, ego_xy, sin_psi, cos_psi):
        """Heading-up transform: ego forward maps to screen-up.

        right component = -dx*sin + dy*cos -> +x on screen
        forward component =  dx*cos + dy*sin -> -y on screen (up)
        """
        d = pts - ego_xy
        right = -d[:, 0] * sin_psi + d[:, 1] * cos_psi
        fwd = d[:, 0] * cos_psi + d[:, 1] * sin_psi
        sx = self.minimap_width * 0.5 + right * self.scale
        sy = self.minimap_height * EGO_ANCHOR_Y - fwd * self.scale
        return sx, sy

    def get_surface(self, player):
        surf = self._surface
        surf.fill(BG_COLOR)

        tr = player.get_transform()
        ego_xy = np.array([tr.location.x, tr.location.y], dtype=np.float32)
        psi = math.radians(tr.rotation.yaw)
        sin_psi, cos_psi = math.sin(psi), math.cos(psi)

        # only segments near the ego are relevant at fixed zoom
        view_range = (max(self.minimap_width, self.minimap_height)
                      / self.scale) * 0.8 + 10.0
        d = self._seg_a - ego_xy
        mask = (np.abs(d[:, 0]) < view_range) & (np.abs(d[:, 1]) < view_range)
        if mask.any():
            ax, ay = self._world_to_screen(self._seg_a[mask], ego_xy,
                                           sin_psi, cos_psi)
            bx, by = self._world_to_screen(self._seg_b[mask], ego_xy,
                                           sin_psi, cos_psi)
            for i in range(len(ax)):
                pygame.draw.line(surf, ROAD_COLOR,
                                 (int(ax[i]), int(ay[i])),
                                 (int(bx[i]), int(by[i])), 2)

        # route polyline (only the nearby part)
        if self._route_world is not None and len(self._route_world) > 1:
            rd = self._route_world - ego_xy
            rmask = (np.abs(rd[:, 0]) < view_range * 2.0) & \
                    (np.abs(rd[:, 1]) < view_range * 2.0)
            if rmask.sum() > 1:
                rx, ry = self._world_to_screen(self._route_world[rmask],
                                               ego_xy, sin_psi, cos_psi)
                pts = list(zip(rx.astype(int), ry.astype(int)))
                pygame.draw.lines(surf, ROUTE_COLOR, False, pts, 3)

        # ego marker: heading-up means it always points straight up
        cx = self.minimap_width * 0.5
        cy = self.minimap_height * EGO_ANCHOR_Y
        pygame.draw.polygon(surf, EGO_COLOR,
                            [(cx, cy - 8), (cx - 5, cy + 6), (cx + 5, cy + 6)])

        pygame.draw.rect(surf, (0, 0, 0),
                         surf.get_rect(), 2)   # thin border
        return surf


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
            self.rect.bottomright = (
                screen.get_width() - self.minimap.margin - MINIMAP_OFFSET_X,
                screen.get_height() - self.minimap.margin)
        elif align == "topleft":
            self.rect.topleft = (self.minimap.margin, self.minimap.margin)
        else:
            self.rect.center = screen.get_rect().center

    def update(self):
        self.image = self.minimap.get_surface(self.player)
