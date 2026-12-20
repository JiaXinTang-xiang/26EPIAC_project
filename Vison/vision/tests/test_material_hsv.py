"""HSV 场景标定、同色多件与物料后端切换的回归。"""

from pathlib import Path
import tempfile
import unittest

import cv2
import numpy as np

from Vison.vision.camera import CameraFrame
from Vison.vision.main import process_frame
from Vison.vision.material_hsv import (
    HsvMaterialDetector, HsvProfile, HsvRange, MaterialConfirmation, estimate_range, sample_patch,
)
from Vison.vision.uart_protocol import AMBIGUOUS, CMD_MATERIAL, OK, SOF_HOST, FrameParser, encode_result, track_sample


class HsvTests(unittest.TestCase):
    def test_fixed_pick_reports_only_selected_colors_and_one_candidate_per_color(self):
        profile = HsvProfile(640, 480, "raw_image_px", {
            1: HsvRange(175, 8, 100, 255, 80, 255),
            2: HsvRange(24, 35, 100, 255, 80, 255),
            3: HsvRange(105, 130, 100, 255, 80, 255),
        })
        image = np.full((480, 640, 3), (0, 0, 200), dtype=np.uint8)
        for x, hue in ((90, 178), (220, 178), (350, 28), (480, 120)):
            cv2.circle(image, (x, 220), 32, (hue, 220, 200), -1)
        detector = HsvMaterialDetector(profile)

        def detected_colors():
            frame = CameraFrame(cv2.cvtColor(image, cv2.COLOR_HSV2BGR), 1, .05)
            result = process_frame(frame, "material", None, None, detector, selected_colors={1, 2})
            return [item["competition_id"] for item in result["detections"]]

        self.assertEqual(detected_colors(), [2])
        image[:, 150:285] = (0, 0, 200)
        self.assertEqual(detected_colors(), [1, 2])

    def test_material_confirmation_requires_three_distinct_matching_frames(self):
        profile = HsvProfile(320, 240, "undistorted_image_px", {1: HsvRange(175, 8, 100, 255, 80, 255)})
        detector = HsvMaterialDetector(profile)
        confirmation = MaterialConfirmation(.5)
        for frame_id, u in enumerate((80, 95, 110, None, 125), 1):
            image = np.full((240, 320, 3), 200, dtype=np.uint8)
            if u is not None:
                cv2.circle(image, (u, 120), 28, (0, 0, 220), -1)
            frame = CameraFrame(image, frame_id, frame_id * .05, profile.coordinate_space)
            result = process_frame(frame, "material", None, None, detector, confirmation)
            self.assertEqual(result["valid"], frame_id == 3)
            repeat = process_frame(frame, "material", None, None, detector, confirmation)
            self.assertEqual(repeat["valid"], result["valid"])

    def test_grab_preview_confirms_only_selected_color(self):
        profile = HsvProfile(320, 240, "undistorted_image_px", {
            1: HsvRange(175, 8, 100, 255, 80, 255),
            2: HsvRange(24, 35, 100, 255, 80, 255),
        })
        hsv = np.full((240, 320, 3), (0, 0, 200), dtype=np.uint8)
        cv2.circle(hsv, (80, 120), 30, (178, 220, 200), -1)
        cv2.circle(hsv, (230, 120), 30, (28, 220, 200), -1)
        image = cv2.cvtColor(hsv, cv2.COLOR_HSV2BGR)
        detector = HsvMaterialDetector(profile)
        confirmation = MaterialConfirmation(.5)
        for frame_id in range(1, 4):
            frame = CameraFrame(image, frame_id, frame_id * .03, profile.coordinate_space)
            result = process_frame(frame, "material", None, None, detector, confirmation, target_color=2)
            self.assertEqual([item["competition_id"] for item in result["detections"]],
                             [2] if frame_id == 3 else [])
        self.assertEqual(track_sample(result, (160, 120), .1, .5, color_id=2)[-2:], (70, 0))
        self.assertNotEqual(track_sample(result, (160, 120), .1, .5)[0], OK)

    def test_grab_preview_rejects_two_equally_good_same_color_objects(self):
        profile = HsvProfile(320, 240, "undistorted_image_px", {1: HsvRange(175, 8, 100, 255, 80, 255)})
        image = np.full((240, 320, 3), 200, dtype=np.uint8)
        cv2.circle(image, (80, 120), 30, (0, 0, 220), -1)
        cv2.circle(image, (230, 120), 30, (0, 0, 220), -1)
        detector = HsvMaterialDetector(profile)
        confirmation = MaterialConfirmation(.5)
        for frame_id in range(1, 4):
            packet = CameraFrame(image, frame_id, frame_id * .03, profile.coordinate_space)
            result = process_frame(packet, "material", None, None, detector, confirmation, target_color=1)
            self.assertEqual((result["status"], result["detections"]), ("ambiguous", []))
            self.assertEqual(len(process_frame(packet, "material", None, None, detector)["detections"]), 2)
        image[:, 170:] = 200
        for frame_id in range(4, 7):
            packet = CameraFrame(image, frame_id, frame_id * .03, profile.coordinate_space)
            result = process_frame(packet, "material", None, None, detector, confirmation, target_color=1)
            self.assertEqual(len(result["detections"]), int(frame_id == 6))

    def test_seeded_take_color_rejects_background_and_keeps_light_variations(self):
        hsv = np.full((120, 160, 3), (27, 170, 180), dtype=np.uint8)
        hsv[30:90, 45:110] = (178, 185, 156)
        hsv[50:75, 80:96] = (2, 219, 237)
        hsv[52:56, 62:65] = (27, 190, 187)
        hsv[40:46, 82:88] = (0, 8, 240)
        bgr = cv2.cvtColor(hsv, cv2.COLOR_HSV2BGR)
        pixels = sample_patch(bgr, (16, 20, 124, 98), color_id=1)
        self.assertGreater(len(pixels), 2500)
        self.assertTrue(all(h <= 3 or h >= 176 for h in pixels[:, 0]))
        bounds, _ = estimate_range([pixels], 1)
        self.assertFalse(bounds.overlaps(HsvRange(23, 34, 100, 240, 90, 230)))
        colors = np.uint8([[[178, 180, 102], [2, 220, 254], [27, 190, 187]]])
        self.assertEqual(bounds.mask(colors).tolist(), [[255, 255, 0]])

    def test_mismatched_later_sample_is_rejected(self):
        red = np.tile([176, 185, 145], (600, 1))
        yellow = np.tile([28, 190, 180], (25, 1))
        with self.assertRaisesRegex(ValueError, "色相差异"):
            estimate_range([red, yellow], 1)

    def test_red_wrap_preserves_multiple_objects_and_wire_records(self):
        hsv = np.full((240, 320, 3), (0, 0, 200), dtype=np.uint8)
        cv2.circle(hsv, (80, 90), 20, (178, 215, 160), -1)
        cv2.circle(hsv, (160, 90), 20, (2, 225, 175), -1)
        cv2.circle(hsv, (250, 90), 20, (63, 230, 180), -1)
        frame = cv2.cvtColor(hsv, cv2.COLOR_HSV2BGR)
        samples = [sample_patch(frame, (u - 8, 82, u + 8, 98)) for u in (80, 160)]
        bounds, middle = estimate_range(samples, 1)
        self.assertGreater(bounds.h_min, bounds.h_max)
        self.assertIn(middle[0], (0, 179))
        profile = HsvProfile(320, 240, "undistorted_image_px", {1: bounds}, (40, 40, 220, 140), min_area=150)
        packet = CameraFrame(frame, 10, 4., profile.coordinate_space)
        result = process_frame(packet, "material", None, None, HsvMaterialDetector(profile))
        np.testing.assert_allclose([item["center"] for item in result["detections"]],
                                   [(80., 90.), (160., 90.)], atol=.2)
        self.assertEqual(result["point_method"], "hsv_ellipse_center")
        command, data = FrameParser(SOF_HOST).feed(encode_result("material", 1, result, 4.1, .5))[0]
        self.assertEqual(command, CMD_MATERIAL)
        self.assertEqual(data, bytes((1, 0, 0, 2, 1, 80, 0, 90, 0, 1, 160, 0, 90, 0)))

    def test_ellipse_area_and_tracking_selection(self):
        profile = HsvProfile(320, 240, "undistorted_image_px", {1: HsvRange(175, 8, 100, 255, 80, 255)})
        self.assertEqual((profile.min_area, profile.max_area), (1800, 15000))
        image = np.full((240, 320, 3), 200, dtype=np.uint8)
        cv2.ellipse(image, (62, 70), (39, 23), 25, 0, 360, (0, 0, 220), -1)
        cv2.circle(image, (155, 70), 29, (0, 0, 220), 5)
        cv2.circle(image, (212, 25), 12, (0, 0, 220), -1)
        cv2.circle(image, (242, 154), 73, (0, 0, 220), -1)
        packet = CameraFrame(image, 2, 4., profile.coordinate_space)
        result = process_frame(packet, "material", None, None, HsvMaterialDetector(profile))
        solid, = result["detections"]
        np.testing.assert_allclose(solid["center"], (62, 70), atol=.5)
        self.assertGreater(solid["fill_ratio"], .85)
        self.assertEqual(track_sample(result, (62, 70), 4.1, .5)[0], OK)
        result["detections"].append(dict(solid, center=(155, 70)))
        self.assertEqual(track_sample(result, (62, 70), 4.1, .5)[0], AMBIGUOUS)

    def test_full_frame_edge_material_can_still_feed_tracking(self):
        profile = HsvProfile(320, 240, "undistorted_image_px", {1: HsvRange(175, 8, 100, 255, 80, 255)})
        image = np.full((240, 320, 3), 200, dtype=np.uint8)
        cv2.ellipse(image, (305, 120), (40, 25), 0, 0, 360, (0, 0, 220), -1)
        packet = CameraFrame(image, 2, 4., profile.coordinate_space)
        result = process_frame(packet, "material", None, None, HsvMaterialDetector(profile))
        blob, = result["detections"]
        self.assertIsNotNone(blob["ellipse"])
        np.testing.assert_allclose(blob["center"], (305, 120), atol=2)
        self.assertGreater(blob["center"][0], 260)
        self.assertEqual(track_sample(result, (160, 120), 4.1, .5)[0], OK)

    def test_broken_edge_uses_visible_shape_and_rejects_thin_noise(self):
        profile = HsvProfile(320, 240, "undistorted_image_px", {1: HsvRange(175, 8, 100, 255, 80, 255)})
        image = np.full((240, 320, 3), 200, dtype=np.uint8)
        cv2.ellipse(image, (90, 110), (44, 29), 12, 0, 360, (0, 0, 220), -1)
        cv2.rectangle(image, (112, 97), (138, 105), (200, 200, 200), -1)
        cv2.rectangle(image, (70, 126), (74, 145), (200, 200, 200), -1)
        cv2.rectangle(image, (36, 180), (241, 190), (0, 0, 220), -1)
        packet = CameraFrame(image, 2, 4., profile.coordinate_space)
        result = process_frame(packet, "material", None, None, HsvMaterialDetector(profile))
        blob, = result["detections"]
        np.testing.assert_allclose(blob["center"], (90, 110), atol=6)
        self.assertEqual(track_sample(result, (160, 120), 4.1, .5)[0], OK)

    def test_overlap_rejects_ambiguous_color_and_profile_can_be_reloaded(self):
        profile = HsvProfile(160, 160, "raw_image_px", {
            3: HsvRange(105, 125, 150, 255, 120, 255),
            6: HsvRange(108, 120, 150, 255, 120, 255),
        }, min_area=150, min_minor_axis=15, max_major_axis=90)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "config.json"
            profile.save(path)
            self.assertEqual(HsvProfile.load(path), profile)
        hsv = np.full((160, 160, 3), (0, 0, 180), dtype=np.uint8)
        cv2.circle(hsv, (75, 72), 23, (115, 210, 190), -1)
        frame = cv2.cvtColor(hsv, cv2.COLOR_HSV2BGR)
        blobs, mask, conflicts = HsvMaterialDetector(profile).detect(frame, "raw_image_px", preview_color=3)
        self.assertFalse(blobs)
        self.assertEqual(conflicts, 2)
        self.assertEqual(mask[72, 75], 255)
        with self.assertRaises(ValueError):
            HsvMaterialDetector(profile).detect(frame, "undistorted_image_px")
