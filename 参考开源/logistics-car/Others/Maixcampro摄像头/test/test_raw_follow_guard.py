"""Host tests: execute production guard and batch context through AST only."""
import ast
from pathlib import Path
import struct
import unittest

ROOT = Path(__file__).resolve().parents[1]


def load_guard():
    tree = ast.parse((ROOT / 'main.py').read_text(encoding='utf-8'))
    prefixes = ('RAW_FOLLOW_', 'RAW_GRAB_', 'GRAB_ALIGN_', 'CAMERA_MM_PER_PIXEL_')
    nodes = [n for n in tree.body if
             (isinstance(n, ast.Assign) and any(
                 isinstance(t, ast.Name) and t.id.startswith(prefixes) for t in n.targets)) or
             (isinstance(n, ast.ClassDef) and n.name == 'RawFollowGuard')]
    scope = {}
    exec(compile(ast.Module(body=nodes, type_ignores=[]), '<production guard>', 'exec'), scope)
    return scope['RawFollowGuard']


def load_batch(path):
    tree = ast.parse(path.read_text(encoding='utf-8'))
    node = next(n for n in ast.walk(tree) if isinstance(n, ast.ClassDef) and n.name == 'BatchContext')
    scope = {'struct': struct}
    exec(compile(ast.Module(body=[node], type_ignores=[]), str(path), 'exec'), scope)
    return scope['BatchContext']


class FollowGuardTests(unittest.TestCase):
    def setUp(self):
        self.guard = load_guard()()

    def step(self, tick, x=90, y=0, grab=False, valid=True, fresh=True):
        return self.guard.update(tick, valid=valid, fresh=fresh, x_mm=x, y_mm=y, grab_window=grab)

    def test_first_observation_follows_immediately(self):
        self.assertEqual(self.step(0), (True, False))

    def test_slowly_moving_target_grabs_on_second_frame(self):
        self.assertEqual(self.step(0, x=10, grab=True), (True, False))
        self.assertEqual(self.step(40, x=10.5, grab=True), (False, True))

    def test_departing_target_in_window_is_not_grabbed(self):
        self.step(0, x=50, grab=True)
        self.assertEqual(self.step(40, x=58, grab=True), (True, False))

    def test_exit_stops_without_filter_delay(self):
        self.step(0)
        self.assertEqual(self.step(40, x=146), (False, False))
        self.assertEqual(self.guard.reason, 'OUTSIDE')

    def test_hysteresis_does_not_restart_at_exit_edge(self):
        self.step(0, x=146)
        self.assertEqual(self.step(40, x=130), (False, False))
        self.assertEqual(self.step(80, x=124), (True, False))

    def test_slow_departure_hits_no_progress_budget_and_stays_stopped(self):
        for tick in range(0, 1100, 100):
            self.assertTrue(self.step(tick, x=90+tick/100)[0])
        self.assertEqual(self.step(1100, x=101), (False, False))
        self.assertEqual(self.guard.reason, 'NO_PROGRESS')
        for tick in range(1200, 7000, 100):
            self.assertFalse(self.step(tick, x=102)[0])

    def test_continuous_convergence_still_has_attempt_budget(self):
        for tick in range(0, 3500, 100):
            self.assertTrue(self.step(tick, x=124-tick/50)[0])
        self.assertEqual(self.step(3500, x=54), (False, False))
        self.assertEqual(self.guard.reason, 'BUDGET')

    def test_short_occlusion_does_not_renew_attempt(self):
        self.step(0)
        self.step(800, valid=False)
        self.step(850, valid=False)
        self.assertFalse(self.step(1150)[0])

    def test_camera_stall_does_not_rearm_blocked_target(self):
        self.step(0)
        self.step(1100)
        self.step(1200, valid=False, fresh=False)
        self.step(3000, valid=False, fresh=False)
        self.assertFalse(self.step(3040)[0])

    def test_edge_jitter_cannot_extend_no_progress_budget(self):
        for tick in range(0, 1100, 50):
            self.step(tick, x=91 if (tick//50)%2 else 89)
        self.assertFalse(self.step(1100)[0])

    def test_meaningful_return_can_restart_without_waiting_for_exit(self):
        self.step(0)
        self.step(1100)
        self.assertFalse(self.step(1200, x=85)[0])
        self.assertTrue(self.step(1240, x=69)[0])

    def test_actual_leave_and_reentry_rearms(self):
        self.step(0)
        self.step(1100)
        self.step(1200, valid=False)
        self.step(1600, valid=False)
        self.assertTrue(self.step(1640)[0])

    def test_stopped_target_returning_to_grab_window_can_grab(self):
        self.step(0)
        self.step(1100)
        self.step(1200, x=50, grab=True)
        self.assertEqual(self.step(1240, x=50, grab=True), (False, True))

    def test_invalid_and_stale_frames_never_drive_or_grab(self):
        for valid, fresh in [(False, True), (True, False), (False, False)]:
            self.assertEqual(self.step(0, x=0, grab=True, valid=valid, fresh=fresh), (False, False))

    def test_missing_frame_breaks_two_frame_grab_confirmation(self):
        self.step(0, x=0, grab=True)
        self.step(40, valid=False)
        self.assertEqual(self.step(80, x=0, grab=True), (True, False))
        self.assertEqual(self.step(120, x=0, grab=True), (False, True))

    def test_time_budget_handles_tick_wrap(self):
        start = 0xFFFFFF00
        self.step(start)
        self.assertFalse(self.step((start+1100)&0xFFFFFFFF)[0])

    def test_new_item_gets_fresh_camera_attempt(self):
        self.step(0)
        self.step(1100)
        other = load_guard()()
        self.assertEqual(other.update(1200, valid=True, fresh=True, x_mm=90,
                                     y_mm=0, grab_window=False), (True, False))


class BatchHandshakeTests(unittest.TestCase):
    def contexts(self):
        return [load_batch(ROOT/'comm/protocol/uart_protocol.py'), load_batch(ROOT/'main.py')]

    def test_both_batches_advance_only_after_success_and_retry_is_idempotent(self):
        for cls in self.contexts():
            ctx = cls()
            for batch in (1, 2):
                start = struct.pack('<BHBBBBB', 1, batch, batch, 3, 5, 6, 1)
                self.assertEqual(ctx.start(start), 0)
                for index, color in enumerate((5, 6, 1)):
                    self.assertEqual(ctx.start(start), 0)
                    self.assertEqual(ctx.index, index)
                    snapshot = struct.pack('<BBHhhBB', 1, color, 0, 0, 0, 90, 1)
                    ready = ctx.ready(snapshot)
                    self.assertEqual(ctx.state, 'WAIT_ARM')
                    self.assertEqual(ctx.ready(snapshot), ready)
                    self.assertEqual(ctx.index, index)
                    pos = ctx.position(struct.pack('<BhhBB', 1, 50, 50, 90, 0))
                    self.assertEqual(struct.unpack('<BhhBB', pos[4:])[1:3], (0, 0))
                    result = struct.pack('<BHBB', 1, batch, index, 0)
                    self.assertEqual(ctx.result(result), 0)
                    self.assertEqual(ctx.result(result), 0)
                self.assertEqual(ctx.state, 'FINISHED')

    def test_fault_cancels_wait_arm_and_rejects_old_session(self):
        for cls in self.contexts():
            ctx = cls()
            start = struct.pack('<BHBBBBB', 1, 20, 1, 3, 1, 2, 3)
            self.assertEqual(ctx.start(start), 0)
            snapshot = struct.pack('<BBHhhBB', 1, 1, 0, 0, 0, 90, 1)
            ctx.ready(snapshot)
            ctx.cancel()
            self.assertIsNone(ctx.ready(snapshot))
            self.assertEqual(ctx.start(start), 1)


if __name__ == '__main__':
    unittest.main()
