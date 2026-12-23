"""Clock and fix guards shared by the Studio mover and waypoint executor."""

import math
import time


def sample_time(msg):
    stamp = msg.header.stamp
    return stamp.sec * 1_000_000_000 + stamp.nanosec, time.monotonic()


def fresh(sample, now_ns, wall_s):
    # Reject frozen ROS clocks too. Allow small /clock delivery skew.
    return (
        sample is not None
        and sample[0] > 0
        and now_ns > 0
        and -100_000_000 <= now_ns - sample[0] <= 500_000_000
        and 0 <= wall_s - sample[1] <= 1.0
    )


def valid_fix(msg):
    return (
        msg.status.status >= 0
        and math.isfinite(msg.latitude)
        and math.isfinite(msg.longitude)
        and -90 <= msg.latitude <= 90
        and -180 <= msg.longitude <= 180
    )
