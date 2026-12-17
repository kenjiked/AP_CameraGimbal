#!/usr/bin/env python3
"""Standalone: python3 sitl/test_landingpad_scene.py (NumPy and OpenCV aruco)."""
import math
import os
from unittest.mock import patch

import cv2
import numpy as np

if __package__:
    from . import landmark_scene
    from .landingpad_scene import LandingPadScene
else:
    import landmark_scene
    from landingpad_scene import LandingPadScene


HFOV = 54.7


def record_at(height, north=0.0, east=0.0, roll=0.0):
    lat, lon = landmark_scene.ORIGIN
    return {
        'position': {
            'lat_e7': round((lat + north / landmark_scene.EARTH) * 1e7),
            'lon_e7': round((lon + east / (landmark_scene.EARTH * math.cos(math.radians(lat)))) * 1e7),
            'alt_amsl_m': landmark_scene.GROUND + height,
        },
        'vehicle_attitude': {'roll_rad': math.radians(roll), 'pitch_rad': 0.0, 'yaw_rad': 0.0},
        # Gimbal attitude is level-referenced, not composed with vehicle roll.
        # Report a matching gimbal roll to exercise a rotated image as well.
        'gimbal_attitude': {'roll_rad': math.radians(roll), 'pitch_rad': -math.pi / 2, 'yaw_rad': 0.0},
        'thermal': [False, True], 'thermal_aspect': 1.25, 'fov': [HFOV, HFOV],
    }


def run():
    sizes = [(1920, 1080), (320, 180)]
    # Make the standalone test independent of the invoking SITL environment.
    environment = {key: value for key, value in os.environ.items()
                   if not key.startswith('CAMERA_GIMBAL_SITL_PAD_') and key != 'CAMERA_GIMBAL_SITL_TAG_M'}
    with patch.dict(os.environ, environment, clear=True):
        scene = LandingPadScene(sizes)
    detector = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11))
    failures = []
    print('resolution  height  offset N/E  roll  tag pixels  detected  centre error px')
    try:
        for stream, (width, height) in enumerate(sizes):
            for altitude, north, east, roll in ((5, 0, 0, 0), (10, 0, 0, 0), (15, 0, 0, 0), (10, 1, 1, 10), (10, -1.5, 0.5, -8)):
                record = record_at(altitude, north, east, roll)
                record['thermal'] = [False, False]
                valid = scene.update(record)
                assert valid, 'valid nadir pose rejected'
                image = scene.render(stream, record, valid)
                assert image.shape == (height, width, 3) and image.dtype == np.uint8
                # Use the original projection helper as an independent reference.
                half = scene.tag_m / 2
                points = [tuple(scene.pad)] + [tuple(scene.pad + offset) for offset in
                                              ((half, -half), (half, half), (-half, half), (-half, -half))]
                with patch.object(landmark_scene, 'LANDMARKS', points):
                    projected = landmark_scene.project(*landmark_scene.camera_from_telemetry(record),
                                                       HFOV, width / height, width, height)
                expected = np.array(projected[0])
                square = np.array(projected[1:])
                tag_pixels = float(np.min(np.linalg.norm(square - np.roll(square, 1, axis=0), axis=1)))
                corners, ids, _ = detector.detectMarkers(cv2.cvtColor(image, cv2.COLOR_RGB2GRAY))
                matches = [] if ids is None else np.flatnonzero(ids.flatten() == 0).tolist()
                error = None
                if matches:
                    detected_centre = corners[matches[0]].reshape(4, 2).mean(axis=0)
                    error = float(np.linalg.norm(detected_centre - expected))
                    if error > 2.0:
                        failures.append(f'{width}x{height} at {altitude} m: centre error {error:.3f} px')
                elif width == 1920 or tag_pixels >= 20:
                    failures.append(f'{width}x{height} at {altitude} m, offset {north}/{east}: tag 0 missing')
                error_text = '-' if error is None else f'{error:.3f}'
                print(f'{width:4}x{height:<4}  {altitude:4} m  {north:3}/{east:<3}    {roll:2}   '
                      f'{tag_pixels:9.2f}  {"yes" if matches else "no":>8}  {error_text:>15}')
        raw = scene.raw_thermal({}, False)
        assert raw.shape == (512, 640) and raw.dtype == np.uint16
        assert np.all(raw == round((20 + 273.15) * 64))
        # Missing pose and corners behind the camera must yield plain background.
        assert not scene.update({})
        image = scene.render(0, record, False)
        assert np.all(image == scene.BACKGROUND)
        record['gimbal_attitude']['pitch_rad'] = math.pi / 2
        image = scene.render(0, record, scene.update(record))
        assert np.all(image == scene.BACKGROUND)
    finally:
        scene.close()
    assert not failures, '\n'.join(failures)
    print('PASS')


if __name__ == '__main__':
    run()
