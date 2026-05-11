import collections
import math
import weakref
from typing import List

import carla

__all__: List[str] = [
    "CollisionSensor",
    "LaneInvasionSensor",
    "GnssSensor",
]

# ---------------------------------------------------------------------------
# Internal helper – pretty actor name
# ---------------------------------------------------------------------------

def _display_name(actor: carla.Actor, truncate: int = 250) -> str:
    name = " ".join(actor.type_id.replace("_", ".").title().split(".")[1:])
    return (name[: truncate - 1] + "…") if len(name) > truncate else name


# ---------------------------------------------------------------------------
# Collision sensor
# ---------------------------------------------------------------------------

class CollisionSensor:
    """Wrapper around *sensor.other.collision*."""

    def __init__(self, parent: carla.Actor, hud):
        world = parent.get_world()
        bp = world.get_blueprint_library().find("sensor.other.collision")
        self.sensor = world.spawn_actor(bp, carla.Transform(), attach_to=parent)
        self._hud = hud
        self._history = []  # (frame, intensity)
        weak_self = weakref.ref(self)
        self.sensor.listen(lambda e: CollisionSensor._on_collision(weak_self, e))

    def get_collision_history(self):
        hist = collections.defaultdict(int)
        for frame, intensity in self._history:
            hist[frame] += intensity
        return hist

    @staticmethod
    def _on_collision(weak_self, event):
        self = weak_self()
        if not self:
            return
        actor_type = _display_name(event.other_actor)
        self._hud.notification(f"Collision with '{actor_type}'")
        imp = event.normal_impulse
        intensity = math.sqrt(imp.x ** 2 + imp.y ** 2 + imp.z ** 2)
        self._history.append((event.frame, intensity))
        if len(self._history) > 4000:
            self._history.pop(0)

        # ★新增：本帧内发生过碰撞 → 置 1
        self._hud.collision_flag = 1
        
        # Store detailed collision information
        self._hud.last_collision_actor = event.other_actor.type_id
        self._hud.last_collision_impulse = f"{imp.x:.2f},{imp.y:.2f},{imp.z:.2f}"


# ---------------------------------------------------------------------------
# Lane invasion sensor
# ---------------------------------------------------------------------------

class LaneInvasionSensor:
    """Wrapper around *sensor.other.lane_invasion*."""

    def __init__(self, parent: carla.Actor, hud):
        world = parent.get_world()
        bp = world.get_blueprint_library().find("sensor.other.lane_invasion")
        self.sensor = world.spawn_actor(bp, carla.Transform(), attach_to=parent)
        self._hud = hud
        weak_self = weakref.ref(self)
        self.sensor.listen(lambda e: LaneInvasionSensor._on_invasion(weak_self, e))

    @staticmethod
    def _on_invasion(weak_self, event):
        self = weak_self()
        if not self:
            return
        lane_types = {x.type for x in event.crossed_lane_markings}
        names = [str(x).split()[-1] for x in lane_types]
        self._hud.notification("Crossed line " + " and ".join(names))

        # ★新增：本帧内发生过侵线 → 置 1
        self._hud.lane_invasion_flag = 1
        
        # Store detailed lane invasion information
        if event.crossed_lane_markings:
            last_marking = event.crossed_lane_markings[-1]
            self._hud.last_lane_invasion_type = str(last_marking.type).split('.')[-1]
            self._hud.last_lane_invasion_color = str(last_marking.color).split('.')[-1]


# ---------------------------------------------------------------------------
# GNSS sensor
# ---------------------------------------------------------------------------

class GnssSensor:
    """Lightweight helper for *sensor.other.gnss*."""

    def __init__(self, parent: carla.Actor):
        world = parent.get_world()
        bp = world.get_blueprint_library().find("sensor.other.gnss")
        trans = carla.Transform(carla.Location(x=1.0, z=2.8))
        self.sensor = world.spawn_actor(bp, trans, attach_to=parent)
        self.lat = 0.0
        self.lon = 0.0
        weak_self = weakref.ref(self)
        self.sensor.listen(lambda e: GnssSensor._on_gnss(weak_self, e))

    @property
    def lat_lon(self):
        """Return (latitude, longitude) tuple"""
        return (self.lat, self.lon)

    @staticmethod
    def _on_gnss(weak_self, event):
        self = weak_self()
        if not self:
            return
        self.lat = event.latitude
        self.lon = event.longitude

