#!/usr/bin/env python
# Copyright (c) 2025, MIND x AI Lab, University of Louisville
# Licensed under the MIND x AI LAB INTERNAL RESEARCH RESOURCE LICENSE 1.0 (see LICENSE file for details).
# Author(s): Yan Chen <yan.chen.1@louisville.edu>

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

        self.recording = False
        self._camera_transforms = [
            carla.Transform(carla.Location(x=-5.5, z=2.8), carla.Rotation(pitch=-15)),  # chase view
            carla.Transform(carla.Location(x=-0.05, y=-0.2, z=1.30)),                 # hood view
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
    def _spawn_camera(self, transform: carla.Transform) -> carla.Sensor:
        bp = self._parent.get_world().get_blueprint_library().find("sensor.camera.rgb")
        bp.set_attribute("image_size_x", "640")
        bp.set_attribute("image_size_y", "360")
        bp.set_attribute("fov", "120")
        return self._parent.get_world().spawn_actor(bp, transform, attach_to=self._parent)

    def _init_rear_view_camera(self):
        tf = carla.Transform(carla.Location(x=-0.5, z=2.0), carla.Rotation(pitch=5, yaw=180))
        self.rear_view_camera = self._spawn_camera(tf)
        self.rear_view_camera.listen(self._make_mirror_callback("rear"))

    def _init_left_side_camera(self):
        tf = carla.Transform(carla.Location(x=0.5, y=-1, z=1.2), carla.Rotation(pitch=5, yaw=180))
        self.side_rear_view_camera = self._spawn_camera(tf)
        self.side_rear_view_camera.listen(self._make_mirror_callback("left"))

    def _init_right_side_camera(self):
        tf = carla.Transform(carla.Location(x=0.5, y=1, z=1.2), carla.Rotation(pitch=5, yaw=180))
        self.right_side_rear_view_camera = self._spawn_camera(tf)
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
    def render(self, display: pygame.Surface) -> None:
        if self.surface:
            display.blit(self.surface, (0, 0))

        def _blit_mirror(surf, pos, size):
            if surf is None:
                return
            border = pygame.Rect(pos[0] - 3, pos[1] - 3, size[0] + 6, size[1] + 6)
            pygame.draw.rect(display, (0, 0, 0), border, 3)
            display.blit(pygame.transform.scale(surf, size), pos)

        screen_w = display.get_width()
        _blit_mirror(self.rear_view_surface, (screen_w - 1700, 200), (300, 100))
        _blit_mirror(self.side_rear_view_surface, (1000, 540), (210, 130))
        _blit_mirror(self.right_side_rear_view_surface, (3135, 550), (220, 125))
