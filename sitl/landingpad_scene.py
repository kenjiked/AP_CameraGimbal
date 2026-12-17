"""Geometrically nominal flat-ground landing pad for camera SITL.

The orthophoto has north at the top and east at the right. Sizes are in
metres; TAG_M measures the black square, excluding its one-cell white margin.
"""
import math
import os
from types import SimpleNamespace

import cv2
import numpy as np

if __package__:
    from .landmark_scene import EARTH, GROUND, ORIGIN, LandmarkScene, camera_from_telemetry
    from .image_controls import ImageControls
else:
    from landmark_scene import EARTH, GROUND, ORIGIN, LandmarkScene, camera_from_telemetry
    from image_controls import ImageControls


class LandingPadScene(LandmarkScene):
    BACKGROUND = (112, 124, 108)

    def __init__(self, sizes):
        # Do not initialize LandmarkScene's deliberate optical errors.
        self.sizes = sizes
        self.controls = ImageControls()
        self.manager = None
        self.tiles = SimpleNamespace(tiles_pending=lambda: 0)
        self.pose = None
        lat = float(os.environ.get('CAMERA_GIMBAL_SITL_PAD_LAT', ORIGIN[0]))
        lon = float(os.environ.get('CAMERA_GIMBAL_SITL_PAD_LON', ORIGIN[1]))
        self.alt = float(os.environ.get('CAMERA_GIMBAL_SITL_PAD_ALT', GROUND))
        self.tag_m = float(os.environ.get('CAMERA_GIMBAL_SITL_TAG_M', 1.0))
        self.pad_m = float(os.environ.get('CAMERA_GIMBAL_SITL_PAD_M', 2.0))
        if not all(math.isfinite(v) for v in (lat, lon, self.alt, self.tag_m, self.pad_m)):
            raise ValueError('landing pad configuration must be finite')
        if not -90 <= lat <= 90 or not -180 <= lon <= 180:
            raise ValueError('invalid landing pad latitude/longitude')
        if self.tag_m <= 0 or self.pad_m <= 0:
            raise ValueError('landing pad and tag sizes must be positive')
        self.pad = np.array([(lat - ORIGIN[0]) * EARTH,
                             (lon - ORIGIN[1]) * EARTH * math.cos(math.radians(ORIGIN[0]))])
        # Include the white margin even if a tag larger than the disc is requested.
        self.side = max(4 * self.pad_m, 8.0, 2 * self.tag_m)
        size = 4096
        coordinate = ((np.arange(size) + 0.5) / size - 0.5) * self.side
        noise = np.random.default_rng(0).integers(-3, 4, (size, size), dtype=np.int16)
        self.texture = (noise[:, :, None] + np.array(self.BACKGROUND, dtype=np.int16)).astype(np.uint8)
        disc = coordinate[:, None] ** 2 + coordinate[None, :] ** 2 <= (self.pad_m / 2) ** 2
        self.texture[disc] = (240, 110, 20)
        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
        cells = dictionary.markerSize + 2  # payload plus one black border cell per side
        marker = cv2.aruco.generateImageMarker(dictionary, 0, cells)
        margin = np.abs(coordinate) < self.tag_m / 2 + self.tag_m / cells
        self.texture[np.ix_(margin, margin)] = 255
        inside = np.flatnonzero(np.abs(coordinate) < self.tag_m / 2)
        indices = np.floor((coordinate[inside] / self.tag_m + 0.5) * cells).astype(int)
        self.texture[np.ix_(inside, inside)] = marker[np.ix_(indices, indices)][:, :, None]
        # Texture edges lie half a pixel outside the outermost pixel centres.
        self.source = np.float32([[-0.5, -0.5], [size - 0.5, -0.5],
                                  [size - 0.5, size - 0.5], [-0.5, size - 0.5]])
        half = self.side / 2
        self.corners = self.pad + np.array([[half, -half], [half, half],
                                            [-half, half], [-half, -half]])

    def update(self, record):
        self.pose = camera_from_telemetry(record)
        if self.pose is None:
            return False
        centre, camera = self.pose
        centre[2] += GROUND - self.alt
        return bool(np.isfinite(centre).all() and np.isfinite(camera).all() and centre[2] > 0)

    def render(self, stream, record, valid):
        width, height = self.sizes[stream]
        thermal = record['thermal'][stream]
        image = np.full((height, width, 3), self.BACKGROUND, np.uint8)
        if valid and self.pose is not None:
            centre, camera = self.pose
            # Same forward/right/down rays, pixel centres and intrinsics as project().
            rays = np.column_stack((self.corners - centre[:2], np.full(4, centre[2]))) @ camera
            if np.isfinite(rays).all() and (rays[:, 0] > 0).all():
                half = math.tan(math.radians(record['fov'][stream]) / 2)
                aspect = record.get('thermal_aspect', width / height) if thermal else width / height
                normalized = rays[:, 1:] / rays[:, :1] / np.array([half, half / aspect])
                pixels = (normalized + 1) * np.array([width, height]) / 2 - 0.5
                if np.isfinite(pixels).all():
                    transform = cv2.getPerspectiveTransform(self.source, pixels.astype(np.float32))
                    image = cv2.warpPerspective(self.texture, transform, (width, height),
                                                flags=cv2.INTER_LINEAR, borderValue=self.BACKGROUND)
        self.controls.apply(image, record.get('image', {}), thermal)  # exposure reporting only
        return image

    def raw_thermal(self, record, valid, hfov=None):
        return np.full((512, 640), round((20 + 273.15) * 64), np.uint16)

    # thermal_metadata() and close() are identical to LandmarkScene.
