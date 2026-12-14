import math
import unittest


class TrajectoryTransferTests(unittest.TestCase):
    def setUp(self):
        from path_planner.trajectory_transfer import TrajectorySample

        self.sample_type = TrajectorySample

    def make_samples(self):
        return [
            self.sample_type(0, 100.0, 200.0, 0.0, 400.0, 0.0, 0.0),
            self.sample_type(20, 108.0, 200.0, 4.0, 400.0, 20.0, 200.0),
            self.sample_type(40, 116.0, 201.0, 8.0, 380.0, 30.0, 200.0),
        ]

    def test_trajectory_frames_round_trip_and_chunk_continuity(self):
        from path_planner.trajectory_transfer import (
            TRAJ_BEGIN,
            TRAJ_CHUNK,
            TRAJ_COMMIT,
            decode_trajectory_frames,
            encode_trajectory_frames,
        )

        frames = encode_trajectory_frames(self.make_samples(), session_id=7, samples_per_chunk=2)
        self.assertEqual(frames[0].message_type, TRAJ_BEGIN)
        self.assertEqual(frames[-1].message_type, TRAJ_COMMIT)
        self.assertEqual(sum(frame.message_type == TRAJ_CHUNK for frame in frames), 2)
        decoded = decode_trajectory_frames(frames)
        self.assertEqual(decoded.session_id, 7)
        self.assertEqual(decoded.samples, self.make_samples())

    def test_trajectory_sample_uses_explicit_fixed_point_units(self):
        from path_planner.trajectory_transfer import decode_sample, encode_sample

        sample = self.sample_type(120, 123.45, -67.89, 359.12, 1800.4, -120.6, 999.9)
        decoded = decode_sample(encode_sample(sample), 0)
        self.assertEqual(decoded.t_ms, 120)
        self.assertAlmostEqual(decoded.x_mm, 123.0)
        self.assertAlmostEqual(decoded.y_mm, -68.0)
        self.assertAlmostEqual(decoded.yaw_deg, 359.12, places=2)
        self.assertAlmostEqual(decoded.vx_mm_s, 1800.0)
        self.assertAlmostEqual(decoded.vy_mm_s, -121.0)
        self.assertAlmostEqual(decoded.vw_mrad_s, 1000.0)

    def test_trajectory_rejects_reversed_timestamps_and_non_finite_values(self):
        from path_planner.trajectory_transfer import (
            RouteTrajectoryError,
            TrajectorySample,
            encode_trajectory_frames,
        )

        with self.assertRaises(RouteTrajectoryError):
            encode_trajectory_frames([
                TrajectorySample(20, 0, 0, 0, 0, 0, 0),
                TrajectorySample(10, 0, 0, 0, 0, 0, 0),
            ], session_id=1)
        with self.assertRaises(RouteTrajectoryError):
            encode_trajectory_frames([
                TrajectorySample(0, math.nan, 0, 0, 0, 0, 0),
            ], session_id=1)

    def test_trajectory_rejects_excessive_velocity_and_corrupt_commit(self):
        from path_planner.trajectory_transfer import (
            RouteTrajectoryError,
            TrajectorySample,
            decode_trajectory_frames,
            encode_trajectory_frames,
        )

        with self.assertRaises(RouteTrajectoryError):
            encode_trajectory_frames([
                TrajectorySample(0, 0, 0, 0, 1901, 0, 0),
            ], session_id=1)
        frames = encode_trajectory_frames(self.make_samples(), session_id=1)
        broken = list(frames)
        payload = bytearray(broken[-1].payload)
        payload[-1] ^= 0x01
        broken[-1] = broken[-1].__class__(broken[-1].message_type, bytes(payload))
        with self.assertRaises(RouteTrajectoryError):
            decode_trajectory_frames(broken)


if __name__ == "__main__":
    unittest.main()
