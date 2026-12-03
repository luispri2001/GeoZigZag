"""ROS adapter checks for stale motion feedback fail-safe behavior."""

from pathlib import Path
import unittest

from geozigzag_gazebo.observations import (
    DriveDistance,
    ObservationController,
    ObservationProfile,
    OdometryPose,
)
from geozigzag_gazebo.scenario import RobotPoseConfig, load_scenario_config

try:
    from geometry_msgs.msg import Twist
    from geozigzag_gazebo.observation_runner import ObservationRunner
except ImportError:
    Twist = None
    ObservationRunner = None


@unittest.skipIf(ObservationRunner is None, "ROS 2 Python messages are unavailable")
class ObservationRunnerTests(unittest.TestCase):
    def test_stale_imu_publishes_zero_twist_even_with_fresh_odometry(self):
        package_root = Path(__file__).resolve().parents[1]
        scenario = load_scenario_config(package_root / "config/scenarios/baseline.yaml")
        profile = ObservationProfile(
            name="stale_imu_test",
            initial_pose=RobotPoseConfig(x_m=-6.5, y_m=-0.5),
            pose_presets={},
            actions=(DriveDistance(distance_m=1.0, speed_mps=0.2, timeout_s=12.0),),
        )
        controller = ObservationController(profile, scenario)
        odometry = OdometryPose(0.0, 0.0, 0.0)
        controller.advance(2_000_000_000, odometry)
        controller.advance(2_600_000_000, odometry)

        class Clock:
            def now(self):
                class TimeValue:
                    nanoseconds = 2_650_000_000

                return TimeValue()

        class Publisher:
            def __init__(self):
                self.messages = []

            def publish(self, message):
                self.messages.append(message)

        class Timer:
            def __init__(self):
                self.cancelled = False

            def cancel(self):
                self.cancelled = True

        class Logger:
            def error(self, _message):
                pass

        runner = object.__new__(ObservationRunner)
        runner.get_clock = lambda: Clock()
        runner.get_logger = lambda: Logger()
        runner._odometry_pose = odometry
        runner._odometry_stamp_ns = 2_400_000_000
        runner._odometry_imu_stamp_ns = 2_200_000_000
        # A newer IMU has arrived, but it has not yet been fused into odometry.
        runner._imu_yaw = (2_600_000_000, 0.0)
        runner._heading_corrector = object()
        runner._controller = controller
        runner._command_pub = Publisher()
        runner._timer = Timer()
        runner.failed = False

        runner._on_tick()

        self.assertTrue(runner.failed)
        self.assertTrue(runner._timer.cancelled)
        self.assertEqual(len(runner._command_pub.messages), 1)
        self.assertIsInstance(runner._command_pub.messages[0], Twist)
        self.assertEqual(
            (runner._command_pub.messages[0].linear.x, runner._command_pub.messages[0].angular.z),
            (0.0, 0.0),
        )


if __name__ == "__main__":
    unittest.main()
