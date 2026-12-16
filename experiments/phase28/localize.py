"""Causal wheel and IMU pose candidates. No simulated truth or GNSS imports."""

from bisect import bisect_right
from dataclasses import dataclass
import math
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message
import yaml

from experiments.phase23_minimum_acquisition.run import earlier, rotation, stamp

CONFIG = yaml.safe_load(Path(__file__).with_name("config.yaml").read_text())
MODES = ("imu", "ekf_rate", "ekf_heading")
NS = 1_000_000_000


def heading(rot):
    return math.atan2(rot[1, 0], rot[0, 0])


def wrap(value):
    return math.remainder(value, math.tau)


@dataclass(frozen=True)
class Sample:
    stamp: int
    receipt: int
    xy: tuple
    yaw: float


class PlanarEKF:
    def __init__(self, x, y, yaw):
        self.x = np.array([x, y, yaw, 0.0, 0.0])
        self.p = np.diag(CONFIG["initial_variance"])
        self.q = np.diag(CONFIG["process_variance_per_second"])

    def predict(self, dt):
        _, _, yaw, speed, rate = self.x
        angle = yaw + rate * dt / 2
        c, s = math.cos(angle), math.sin(angle)
        self.x += [dt * speed * c, dt * speed * s, dt * rate, 0.0, 0.0]
        self.x[2] = wrap(self.x[2])
        jac = np.eye(5)
        jac[0, 2], jac[1, 2] = -dt * speed * s, dt * speed * c
        jac[0, 3], jac[1, 3] = dt * c, dt * s
        jac[0, 4], jac[1, 4] = -dt * dt * speed * s / 2, dt * dt * speed * c / 2
        jac[2, 4] = dt
        self.p = jac @ self.p @ jac.T + self.q * dt

    def observe(self, index, value, variance):
        error = value - self.x[index]
        if index == 2:
            error = wrap(error)
        gain = self.p[:, index] / (self.p[index, index] + variance)
        self.x += gain * error
        self.x[2] = wrap(self.x[2])
        residual = np.eye(5)
        residual[:, index] -= gain
        self.p = residual @ self.p @ residual.T + np.outer(gain, gain) * variance


def wheel_messages(db, topic):
    sql = """select timestamp,data from messages join topics on topic_id=topics.id
             where name=? order by timestamp,messages.id"""
    for receive, raw in db.execute(sql, (topic,)):
        msg = deserialize_message(raw, Odometry)
        if msg.header.frame_id != "odom" or msg.child_frame_id != "base_link":
            raise ValueError("Unexpected wheel frames")
        yield int(receive), msg


def estimate(db, topic, imu, mount):
    states = {key: [] for key in MODES}
    last = None
    next_emit = None
    last_imu = None
    offset = None
    broken = False
    for receive, msg in wheel_messages(db, topic):
        t = stamp(msg)
        if last is not None and t <= last:
            continue
        i = earlier(imu, t, receive)
        age = t - i[0] if i else math.inf
        if age > CONFIG["maximum_imu_age_s"] * NS:
            if last is not None and t - last > CONFIG["maximum_update_gap_s"] * NS:
                broken = True
            continue
        if broken or (
            last is not None and t - last > CONFIG["maximum_update_gap_s"] * NS
        ):
            break  # position irrecoverable without another source
        if i[2].header.frame_id != "imu_link":
            raise ValueError("Unexpected IMU frame")
        raw = rotation(i[2])
        yaw = heading(raw @ mount.T)
        gyro = i[2].angular_velocity
        rate = float((mount @ np.array([gyro.x, gyro.y, gyro.z]))[2])
        speed = msg.twist.twist.linear.x
        if not all(map(math.isfinite, (yaw, rate, speed))):
            continue
        if offset is None:
            p = msg.pose.pose.position
            ang = heading(rotation(msg.pose.pose))
            offset = wrap(ang - yaw)
            x, y, previous = p.x, p.y, ang
            rates = PlanarEKF(x, y, ang)
            angles = PlanarEKF(x, y, ang)
        angle = wrap(yaw + offset)
        dt = 0.0 if last is None else (t - last) / NS
        mid = previous + wrap(angle - previous) / 2
        x += speed * dt * math.cos(mid)
        y += speed * dt * math.sin(mid)
        previous = angle
        for filt in (rates, angles):
            filt.predict(dt)
            filt.observe(3, speed, CONFIG["forward_speed_variance"])
            if i[0] != last_imu:
                filt.observe(4, rate, CONFIG["yaw_rate_variance"])
        if i[0] != last_imu:
            angles.observe(2, angle, CONFIG["relative_heading_variance"])
        states["imu"].append(Sample(t, receive, (x, y), angle))
        if next_emit is None or t >= next_emit:
            for name, filt in (("ekf_rate", rates), ("ekf_heading", angles)):
                states[name].append(Sample(t, receive, tuple(filt.x[:2]), filt.x[2]))
            period = NS / CONFIG["frequency_hz"]
            if next_emit is None:
                next_emit = t + period
            else:
                while next_emit <= t:
                    next_emit += period
        last, last_imu = t, i[0]
    return states


def at(states, stamps, exposure, receive):
    i = bisect_right(stamps, exposure) - 1
    while i >= 0:
        item = states[i]
        if exposure - item.stamp > CONFIG["maximum_update_gap_s"] * NS:
            break
        if item.receipt <= receive:
            return item
        i -= 1
    return None
