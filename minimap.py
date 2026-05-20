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

        # Uniform scaling factor that fits both axes inside the minimap.
        self.scale = min(self.minimap_width / (max_x - self.min_x),
                         self.minimap_height / (max_y - self.min_y))

        bg = pygame.Surface((self.minimap_width, self.minimap_height))
        bg.fill((50, 50, 50))  # asphalt‑grey background

        road_colour = (200, 200, 200)
        for wp in waypoints:
            start = self._world_to_minimap(wp.transform.location)
            nxt = wp.next(2.0)
            if nxt:
                end = self._world_to_minimap(nxt[0].transform.location)
                pygame.draw.line(bg, road_colour, start, end, 1)

        self.cached_background = bg

    def _ensure_planner(self):
        if self._planner is None:
            resolution = 2.0  # sampling step (m)
            carla_map = self.world.world.get_map()
            dao = GlobalRoutePlannerDAO(carla_map, resolution)
            self._planner = GlobalRoutePlanner(dao, resolution)
            if hasattr(self._planner, "setup"):
                self._planner.setup()

    def _trace_segment(self, a_loc, b_loc):
        """Trace a single segment from a_loc to b_loc, return list of pixel coords."""
        carla_map = self.world.world.get_map()
        a_wp = carla_map.get_waypoint(a_loc)
        b_wp = carla_map.get_waypoint(b_loc)
        if a_wp is None or b_wp is None:
            return None
        self._ensure_planner()
        assert self._planner is not None
        route = self._planner.trace_route(a_wp.transform.location, b_wp.transform.location)
        return [self._world_to_minimap(wp.transform.location) for wp, _ in route]

    def set_destination(self, dest_loc):
        """Plan a single-segment route ego → dest_loc and store as pixel polyline."""
        origin = self.world.player.get_location()
        seg = self._trace_segment(origin, dest_loc)
        if seg is None:
            self._route_pixels = []
            print("WARNING: minimap route disabled: origin or destination "
                  "is not on a driving lane.")
            return False
        self._route_pixels = seg
        return True

    def set_route(self, dest_loc, waypoints):
        """Plan a multi-segment route ego → wp1 → wp2 → ... → dest_loc.

        ``waypoints`` is an iterable of ``carla.Location`` (intermediate stops).
        Failed segments are skipped (with a warning); planning continues with
        the remaining segments so a partial route can still be shown.
        """
        origin = self.world.player.get_location()
        points = [origin] + list(waypoints) + [dest_loc]

        all_pixels = []
        for i in range(len(points) - 1):
            seg = self._trace_segment(points[i], points[i + 1])
            if seg is None:
                print(f"WARNING: minimap route segment {i} disabled "
                      f"(origin or endpoint not on a driving lane).")
                continue
            all_pixels.extend(seg)

        if not all_pixels:
            self._route_pixels = []
            return False
        self._route_pixels = all_pixels
        return True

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
