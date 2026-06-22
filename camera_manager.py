#!/usr/bin/env python
"""camera_manager.py – encapsulates all camera and image‑processing logic for the CARLA client.

Exports
-------
CameraManager : class
    Handles creation of RGB/LiDAR sensors, rear/side mirrors, image queues and
    rendering onto the main Pygame surface.

The public interface is deliberately small so the rest of the simulator code
can remain clean:

    cam_mgr = CameraManager(vehicle, hud)
    cam_mgr.set_sensor(0)      # choose one of the predefined sensors
    cam_mgr.toggle_camera()    # switch between chase & hood transforms
    cam_mgr.render(display)    # blit main view + mirrors each frame

Any call that might block is pushed to a background thread (image queue) to
avoid FPS drops.
"""
from __future__ import annotations

import queue
import threading
import weakref

import carla
import numpy as np
import pygame
from carla import ColorConverter as cc

__all__ = ["CameraManager"]


class CameraManager:  # pylint: disable=too-many-instance-attributes
    """Create and manage the main camera + 3 mirror cameras.

    Parameters
    ----------
    parent_actor : carla.Actor
        Vehicle (or any actor) to which the sensors are attached.
    hud : HUD
        Object that provides `dim` (window size) and `notification` method.
    """

    # -------------------------------- INITIALISATION -------------------------------- #
    def __init__(self, parent_actor: carla.Actor, hud):
        self._parent = parent_actor
        self.hud = hud

        self.sensor = None  # active front sensor
        self.surface: pygame.Surface | None = None  # front view image

        # rear/side mirror cameras
        self.rear_view_camera = None
        self.side_rear_view_camera = None
        self.right_side_rear_view_camera = None
        self.rear_view_surface = None
        self.side_rear_view_surface = None
        self.right_side_rear_view_surface = None
        self._mirror_mask_cache: dict = {}

        self.recording = False
        # Camera offsets tuned for vehicle.tesla.model3 (2026-06-12; the old
        # values were for the much smaller Audi A2). Nudge DRIVER_VIEW if the
        # seating position feels off:
        #   x: + forward / - backward, y: - left / + right, z: height
        self._camera_transforms = [
            carla.Transform(carla.Location(x=-5.5, z=2.8), carla.Rotation(pitch=-15)),  # chase view
            carla.Transform(carla.Location(x=0, y=-0.3, z=1.18)),  # driver view (Model 3)
        ]
        self.transform_index = 1

        self.sensors = [
            ["sensor.camera.rgb", cc.Raw, "Camera RGB"],
            ["sensor.camera.depth", cc.Raw, "Camera Depth (Raw)"],
            ["sensor.camera.depth", cc.Depth, "Camera Depth (Gray Scale)"],
            ["sensor.camera.depth", cc.LogarithmicDepth, "Camera Depth (Log Gray)"],
            [
                "sensor.camera.semantic_segmentation",
                cc.Raw,
                "Camera Semantic (Raw)",
            ],
            [
                "sensor.camera.semantic_segmentation",
                cc.CityScapesPalette,
                "Camera Semantic (CityScapes)",
            ],
            ["sensor.lidar.ray_cast", None, "LiDAR (Ray‑Cast)"],
        ]

        world = self._parent.get_world()
        bp_lib = world.get_blueprint_library()
        for item in self.sensors:
            bp = bp_lib.find(item[0])
            if item[0].startswith("sensor.camera"):
                bp.set_attribute("image_size_x", str(hud.dim[0]))
                bp.set_attribute("image_size_y", str(hud.dim[1]))
                bp.set_attribute("fov", "135")
            elif item[0].startswith("sensor.lidar"):
                bp.set_attribute("range", "50")
            item.append(bp)
        self.index = None  # selected sensor index

        # image queue processed by a separate thread
        self._queue: queue.Queue[carla.Image] = queue.Queue()
        t = threading.Thread(target=self._process_images, daemon=True)
        t.start()

        # spawn mirror cameras
        self._init_rear_view_camera()
        self._init_left_side_camera()
        self._init_right_side_camera()

    # ----------------------------- SENSOR (de)SPAWN API ----------------------------- #
    def set_sensor(self, index: int, notify: bool = True) -> None:
        """Spawn (or re‑spawn) the chosen front sensor and start listening."""
        index %= len(self.sensors)
        needs_respawn = (
            self.index is None or self.sensors[index][0] != self.sensors[self.index][0]
        )
        if needs_respawn:
            if self.sensor is not None:
                self.sensor.destroy()
                self.surface = None
            world = self._parent.get_world()
            self.sensor = world.spawn_actor(
                self.sensors[index][-1],
                self._camera_transforms[self.transform_index],
                attach_to=self._parent,
            )
            weak_self = weakref.ref(self)
            self.sensor.listen(lambda img: CameraManager._enqueue_image(weak_self, img))
        if notify:
            self.hud.notification(self.sensors[index][2])
        self.index = index

    def next_sensor(self) -> None:
        self.set_sensor((self.index or 0) + 1)

    def toggle_camera(self) -> None:
        """Switch between the two predefined camera offsets."""
        self.transform_index = (self.transform_index + 1) % len(self._camera_transforms)
        if self.sensor:
            self.sensor.set_transform(self._camera_transforms[self.transform_index])

    def toggle_recording(self) -> None:
        self.recording = not self.recording
        self.hud.notification(f"Recording {'On' if self.recording else 'Off'}")

    # -------------------------------- IMAGE HANDLING -------------------------------- #
    @staticmethod
    def _enqueue_image(weak_self, image: carla.Image) -> None:  # noqa: D401
        self = weak_self()
        if self:
            self._queue.put(image, block=False)

    def _process_images(self) -> None:
        while True:
            image = self._queue.get()
            if self.sensors[self.index][0].startswith("sensor.lidar"):
                pts = np.frombuffer(image.raw_data, dtype=np.float32).reshape(-1, 4)
                lidar_xy = pts[:, :2]
                lidar_xy *= min(self.hud.dim) / 100.0
                lidar_xy += (0.5 * self.hud.dim[0], 0.5 * self.hud.dim[1])
                lidar_xy = np.fabs(lidar_xy).astype(np.int32)
                lidar_img = np.zeros((*self.hud.dim, 3), dtype=np.uint8)
                lidar_img[tuple(lidar_xy.T)] = 255
                surface = pygame.surfarray.make_surface(lidar_img)
            else:
                arr = (
                    np.frombuffer(image.raw_data, dtype=np.uint8)
                    .reshape((image.height, image.width, 4))[:, :, :3][:, :, ::-1]
                )
                image.convert(self.sensors[self.index][1])
                surface = pygame.surfarray.make_surface(arr.swapaxes(0, 1))
            self.surface = surface
            if self.recording:
                image.save_to_disk(f"_out/{image.frame:08d}")
            self._queue.task_done()

    # ----------------------------- MIRROR CAMERA HELPERS ---------------------------- #
    # Mirror optics tuned for vehicle.tesla.model3 (2026-06-12). The old
    # FOV-120 cameras sat flush with the body looking straight back, so half
    # of each mirror showed the ego's own flank and a follower at 20 m looked
    # tiny. Real mirrors: ~15 deg outward rotation, much narrower FOV.
    #   yaw: 180 = straight back; left mirror 180+13 (back-left),
    #        right mirror 180-13 (back-right).
    def _spawn_camera(self, transform: carla.Transform, fov: float = 60.0) -> carla.Sensor:
        bp = self._parent.get_world().get_blueprint_library().find("sensor.camera.rgb")
        bp.set_attribute("image_size_x", "640")
        bp.set_attribute("image_size_y", "360")
        bp.set_attribute("fov", str(fov))
        return self._parent.get_world().spawn_actor(bp, transform, attach_to=self._parent)

    def _init_rear_view_camera(self):
        # mounted above the roof (an in-cabin camera would only film the
        # car's own interior shell); pitch 0 keeps the glass on the road
        # instead of the sky
        tf = carla.Transform(carla.Location(x=-0.5, z=2.0), carla.Rotation(pitch=0, yaw=180))
        self.rear_view_camera = self._spawn_camera(tf, fov=60.0)
        self.rear_view_camera.listen(self._make_mirror_callback("rear"))

    def _init_left_side_camera(self):
        # y=+-1.15 / z=1.10 sits just OUTSIDE the Model 3 mirror-housing mesh;
        # anything closer to the body and the camera films the inside of the
        # housing shell
        tf = carla.Transform(carla.Location(x=0.75, y=-1.15, z=1.10),
                             carla.Rotation(pitch=-2, yaw=193))
        self.side_rear_view_camera = self._spawn_camera(tf, fov=60.0)
        self.side_rear_view_camera.listen(self._make_mirror_callback("left"))

    def _init_right_side_camera(self):
        tf = carla.Transform(carla.Location(x=0.75, y=1.15, z=1.10),
                             carla.Rotation(pitch=-2, yaw=167))
        self.right_side_rear_view_camera = self._spawn_camera(tf, fov=60.0)
        self.right_side_rear_view_camera.listen(self._make_mirror_callback("right"))

    def _make_mirror_callback(self, which: str):  # noqa: D401
        mapping = {
            "rear": "rear_view_surface",
            "left": "side_rear_view_surface",
            "right": "right_side_rear_view_surface",
        }
        attr_name = mapping[which]

        def _cb(image: carla.Image):
            arr = (
                np.frombuffer(image.raw_data, dtype=np.uint8)
                .reshape((image.height, image.width, 4))[:, :, :3][:, :, ::-1]
            )
            surf = pygame.surfarray.make_surface(arr.swapaxes(0, 1))
            surf = pygame.transform.flip(surf, True, False)
            setattr(self, attr_name, surf)

        return _cb

    # -------------------------------- RENDERING ------------------------------------- #
    # Mirror window layout — everything is a FRACTION of the window size, so
    # it adapts to any resolution (tuned on 3840x720, FOV 135, Model 3,
    # driver seat y=-0.35):
    #   * "left" sits where the real left mirror appears in the wide view
    #     (~56 deg left of straight ahead),
    #   * "right" cannot appear inside a 135 deg FOV (it would need ~146 deg),
    #     so it is pinned near the right screen edge at the same height,
    #   * "rear" (interior mirror) is top-of-windshield, up-right of the driver.
    # Keys: cx, cy = window centre (fraction of W / H); w = width (fraction
    # of W, height = w / aspect); round_out / round_in = corner rounding of
    # the outboard / inboard edge as a fraction of mirror height (the Model 3
    # housings are strongly rounded on the outboard corners).
    MIRROR_LAYOUT = {
        "rear":  dict(cx=0.605, cy=0.223, w=0.120, aspect=3.10,
                      round_out=0.38, round_in=0.38, out_edge="left"),
        "left":  dict(cx=0.272, cy=0.775, w=0.080, aspect=1.60,
                      round_out=0.55, round_in=0.28, out_edge="left"),
        "right": dict(cx=0.915, cy=0.775, w=0.080, aspect=1.60,
                      round_out=0.55, round_in=0.28, out_edge="right"),
    }
    MIRROR_BORDER = (16, 16, 18)   # housing colour around the glass
    MIRROR_BORDER_PX = 4

    def _mirror_mask(self, size, radii):
        """White rounded-rect alpha mask (cached) used to shape the glass."""
        key = (size, radii)
        mask = self._mirror_mask_cache.get(key)
        if mask is None:
            tl, tr, br, bl = radii
            mask = pygame.Surface(size, pygame.SRCALPHA)
            pygame.draw.rect(mask, (255, 255, 255, 255), mask.get_rect(),
                             border_top_left_radius=tl,
                             border_top_right_radius=tr,
                             border_bottom_right_radius=br,
                             border_bottom_left_radius=bl)
            self._mirror_mask_cache[key] = mask
        return mask

    def render(self, display: pygame.Surface) -> None:
        if self.surface:
            display.blit(self.surface, (0, 0))

        screen_w, screen_h = display.get_size()
        b = self.MIRROR_BORDER_PX

        def _blit_mirror(surf, layout):
            if surf is None:
                return
            w = int(layout["w"] * screen_w)
            h = max(1, int(w / layout["aspect"]))
            x = int(layout["cx"] * screen_w - w / 2)
            y = int(layout["cy"] * screen_h - h / 2)
            r_out = int(h * layout["round_out"])
            r_in = int(h * layout["round_in"])
            if layout["out_edge"] == "left":
                radii = (r_out, r_in, r_in, r_out)   # tl, tr, br, bl
            else:
                radii = (r_in, r_out, r_out, r_in)
            glass = pygame.transform.smoothscale(surf, (w, h)).convert_alpha()
            glass.blit(self._mirror_mask((w, h), radii), (0, 0),
                       special_flags=pygame.BLEND_RGBA_MIN)
            # housing: a slightly larger dark plate behind the glass
            tl, tr, br, bl = radii
            pygame.draw.rect(display, self.MIRROR_BORDER,
                             pygame.Rect(x - b, y - b, w + 2 * b, h + 2 * b),
                             border_top_left_radius=tl + b,
                             border_top_right_radius=tr + b,
                             border_bottom_right_radius=br + b,
                             border_bottom_left_radius=bl + b)
            display.blit(glass, (x, y))

        _blit_mirror(self.rear_view_surface, self.MIRROR_LAYOUT["rear"])
        _blit_mirror(self.side_rear_view_surface, self.MIRROR_LAYOUT["left"])
        _blit_mirror(self.right_side_rear_view_surface, self.MIRROR_LAYOUT["right"])
