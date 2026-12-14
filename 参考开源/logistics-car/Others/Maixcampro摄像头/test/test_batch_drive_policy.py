"""Regression tests for immediate batch material approach permission."""
from __future__ import annotations

import ast
from pathlib import Path
import unittest


MAIN = Path(__file__).resolve().parents[1] / "main.py"


def _load_policy():
    tree = ast.parse(MAIN.read_text(encoding="utf-8"))
    function = next(
        node for node in tree.body
        if isinstance(node, ast.FunctionDef) and node.name == "batch_drive_allowed"
    )
    constants = [
        node for node in tree.body
        if isinstance(node, (ast.Assign, ast.AnnAssign)) and
        any(getattr(target, "id", "") in {
            "TARGET_SPEED_MEDIAN_FRAMES", "TARGET_START_SPEED_PX_S",
            "TARGET_RESTART_SPEED_PX_S",
        } for target in getattr(node, "targets", [getattr(node, "target", None)]))
    ]
    module = ast.Module(body=constants + [function], type_ignores=[])
    namespace = {}
    exec(compile(module, str(MAIN), "exec"), namespace)
    return namespace["batch_drive_allowed"]


def _load_partial_policy():
    tree = ast.parse(MAIN.read_text(encoding="utf-8"))
    function = next(
        node for node in tree.body
        if isinstance(node, ast.FunctionDef) and
        node.name == "target_observation_is_usable_for_approach"
    )
    namespace = {}
    exec(compile(ast.Module(body=[function], type_ignores=[]),
                 str(MAIN), "exec"), namespace)
    return namespace["target_observation_is_usable_for_approach"]


BASE = dict(stationary_target_frames=2, target_speed=0.0,
            target_motion_moving=False, target_was_missing=False,
            grab_align_stable=False, partial_target_frames=0)


class BatchDrivePolicyTests(unittest.TestCase):
    def test_selected_partial_target_remains_usable_for_approach(self):
        usable = _load_partial_policy()
        self.assertTrue(usable(valid=True, selected_is_target=True,
                               partial=True))
        self.assertFalse(usable(valid=False, selected_is_target=True,
                                partial=True))

    def test_tracking_loop_uses_the_immediate_drive_policy(self):
        source = MAIN.read_text(encoding="utf-8")
        self.assertIn("drive_valid=batch_drive_allowed(", source)
        self.assertIn("target_motion_moving=target_motion_moving", source)

    def test_stationary_target_can_drive_before_stop_state_is_confirmed(self):
        allowed = _load_policy()
        self.assertTrue(allowed(
            selected_is_target=True,
            full_valid=True,
            approach_allowed=True,
            chassis_locked=False,
            approach_stationary=False,
            frame_fresh=True,
            **BASE,
        ))

    def test_new_visible_target_can_drive_without_two_frame_wait(self):
        allowed = _load_policy()
        values = dict(BASE)
        values.update(stationary_target_frames=0)
        self.assertTrue(allowed(
            selected_is_target=True,
            full_valid=True,
            approach_allowed=True,
            chassis_locked=False,
            approach_stationary=False,
            frame_fresh=True,
            **values,
        ))

    def test_fresh_partial_position_can_start_approach_without_stop_confirmation(self):
        """A visible partial contour must be enough to start chassis approach."""
        allowed = _load_policy()
        values = dict(BASE)
        values.update(stationary_target_frames=0, partial_target_frames=0)
        self.assertTrue(allowed(
            selected_is_target=True,
            full_valid=False,
            approach_valid=True,
            approach_allowed=True,
            chassis_locked=False,
            approach_stationary=False,
            frame_fresh=True,
            **values,
        ))

    def test_partial_position_follows_when_target_motion_is_detected(self):
        allowed = _load_policy()
        values = dict(BASE)
        values.update(stationary_target_frames=0, partial_target_frames=0,
                      target_speed=12.0, target_motion_moving=True)
        self.assertTrue(allowed(
            selected_is_target=True,
            full_valid=False,
            approach_valid=True,
            approach_allowed=True,
            chassis_locked=False,
            approach_stationary=False,
            frame_fresh=True,
            **values,
        ))

    def test_turntable_motion_does_not_block_fresh_follow(self):
        allowed = _load_policy()
        values = dict(BASE)
        values.update(target_speed=30.0, target_motion_moving=True)
        self.assertTrue(allowed(
            selected_is_target=True,
            full_valid=True,
            approach_valid=True,
            approach_allowed=True,
            chassis_locked=False,
            approach_stationary=False,
            frame_fresh=True,
            **values,
        ))

    def test_stable_partial_target_can_drive_without_grab_permission(self):
        allowed = _load_policy()
        values = dict(BASE)
        values.update(stationary_target_frames=0, partial_target_frames=2)
        self.assertTrue(allowed(
            selected_is_target=True,
            full_valid=True,
            approach_allowed=True,
            chassis_locked=False,
            approach_stationary=False,
            frame_fresh=True,
            **values,
        ))

    def test_explicit_chassis_lock_still_blocks_when_requested(self):
        allowed = _load_policy()
        self.assertFalse(allowed(
            selected_is_target=True,
            full_valid=True,
            approach_allowed=True,
            chassis_locked=True,
            approach_stationary=True,
            frame_fresh=True,
            **BASE,
        ))

    def test_tracking_keeps_visual_approach_enabled_for_later_batch_items(self):
        source = MAIN.read_text(encoding="utf-8")
        self.assertIn("chassis_locked=False", source)

    def test_invalid_or_missing_target_stops(self):
        allowed = _load_policy()
        for values in (
            dict(selected_is_target=False, full_valid=True, approach_allowed=True,
                 chassis_locked=False, approach_stationary=False, frame_fresh=True,
                 **BASE),
            dict(selected_is_target=True, full_valid=False, approach_allowed=True,
                 chassis_locked=False, approach_stationary=False, frame_fresh=True,
                 **BASE),
            dict(selected_is_target=True, full_valid=True, approach_allowed=False,
                 chassis_locked=False, approach_stationary=False, frame_fresh=True,
                 **BASE),
            dict(selected_is_target=True, full_valid=True, approach_allowed=True,
                 chassis_locked=False, approach_stationary=False, frame_fresh=False,
                 **BASE),
        ):
            with self.subTest(values=values):
                self.assertFalse(allowed(**values))

    def test_fast_target_is_followed_without_stationary_confirmation(self):
        allowed = _load_policy()
        self.assertTrue(allowed(
            selected_is_target=True,
            full_valid=True,
            approach_allowed=True,
            chassis_locked=False,
            approach_stationary=False,
            frame_fresh=True,
            stationary_target_frames=2,
            target_speed=30.0,
            target_motion_moving=True,
            target_was_missing=False,
            grab_align_stable=False,
            partial_target_frames=0,
        ))


if __name__ == "__main__":
    unittest.main()
