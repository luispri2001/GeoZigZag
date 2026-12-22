"""Simulation-only sensor adapter for the guarded Phase 2 controller.

The native controller retains its graph, entry, freshness, ARM, motion and stop checks.
No subscription to Gazebo state. The reference is computed from the measured
survey station and the first B waypoint before the simulation starts.
"""
import json
import math
import os
from pathlib import Path
from pyproj import Geod

GEOD = Geod(ellps="WGS84")


def check_isolation(env):
    expected = dict(ROS_DOMAIN_ID="221", ROS_LOCALHOST_ONLY="1",
                    GAZEBO_MASTER_URI="http://127.0.0.1:11566", GAZEBO_IP="127.0.0.1",
                    GZZ3_SCENE="maize")
    if any(env.get(k) != v for k,v in expected.items()):
        raise RuntimeError("Restricted to the isolated local maize simulator")


def measured_xy(origin, lat, lon):
    az,_,d = GEOD.inv(*origin["lat_lon"][::-1],lon,lat)
    e = d*math.sin(math.radians(az))-origin["offset"][0]
    n = d*math.cos(math.radians(az))-origin["offset"][1]
    c,s = math.cos(origin["yaw"]),math.sin(origin["yaw"])
    return c*e+s*n, -s*e+c*n


def signed_odom_speed(
    prev_xy_yaw: tuple[float, float, float] | None,
    curr_xy_yaw: tuple[float, float, float],
    dt_s: float,
) -> float:
    """Compute signed longitudinal wheel speed from consecutive odom poses.

    ROS 2 Humble's libgazebo_ros_diff_drive publishes unsigned ``hypot(dx, dy)/dt``
    in ``twist.linear.x`` when reversing, whereas ``pose.pose`` retains the true
    signed displacement along body +X.
    """
    if prev_xy_yaw is None or not (0.0 < dt_s <= 0.25):
        return 0.0
    dx = curr_xy_yaw[0] - prev_xy_yaw[0]
    dy = curr_xy_yaw[1] - prev_xy_yaw[1]
    dyaw = math.atan2(
        math.sin(curr_xy_yaw[2] - prev_xy_yaw[2]),
        math.cos(curr_xy_yaw[2] - prev_xy_yaw[2]),
    )
    yaw_mid = prev_xy_yaw[2] + 0.5 * dyaw
    return (dx * math.cos(yaw_mid) + dy * math.sin(yaw_mid)) / dt_s


def _wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def causal_median_xy(
    t_ns: int,
    base_fixes: list[tuple[int, tuple[float, float]]],
    motion_history: list[tuple[int, float, float]],
    *,
    max_fix_age_ns: int = 250_000_000,
    propagation_window_ns: int = 650_000_000,
    max_fixes: int = 3,
) -> tuple[float, float, int] | None:
    """Propagate recent GNSS base-frame fixes causally to ``t_ns`` and take component-wise median.

    Requires the newest eligible fix to satisfy ``0 <= t_ns - fix_ts <= max_fix_age_ns``.
    Each eligible fix within ``propagation_window_ns`` (up to ``max_fixes``) is
    forward-propagated to ``t_ns`` along signed wheel-odometry increments rotated
    by the IMU mission-frame heading, rejecting isolated GNSS spikes without lag.
    """
    eligible = [
        (ts, xy) for ts, xy in base_fixes
        if 0 <= t_ns - ts <= propagation_window_ns
    ]
    if not eligible:
        return None
    latest_ts = eligible[-1][0]
    if t_ns - latest_ts > max_fix_age_ns:
        return None
    selected = eligible[-max_fixes:]
    candidates_x: list[float] = []
    candidates_y: list[float] = []
    hist = [h for h in motion_history if h[0] <= t_ns]
    for ft, (bx, by) in selected:
        dx = 0.0
        dy = 0.0
        if hist:
            # Integrate backward from t_ns to ft along signed wheel velocity and IMU heading.
            end_ns = t_ns
            last_v = hist[-1][1]
            last_yaw = hist[-1][2]
            for i in range(len(hist) - 1, -1, -1):
                ts, v_i, yaw_i = hist[i]
                if ts <= ft:
                    dt_s = (end_ns - ft) * 1e-9
                    if dt_s > 0.0:
                        yaw_mid = yaw_i + 0.5 * _wrap_angle(last_yaw - yaw_i)
                        dx += last_v * dt_s * math.cos(yaw_mid)
                        dy += last_v * dt_s * math.sin(yaw_mid)
                    end_ns = ft
                    break
                dt_s = (end_ns - ts) * 1e-9
                if dt_s > 0.0:
                    yaw_mid = yaw_i + 0.5 * _wrap_angle(last_yaw - yaw_i)
                    dx += last_v * dt_s * math.cos(yaw_mid)
                    dy += last_v * dt_s * math.sin(yaw_mid)
                end_ns = ts
                last_v = v_i
                last_yaw = yaw_i
            if end_ns > ft:
                # Fix predates motion buffer; only allow the newest fix to use constant-velocity fallback.
                if ft != latest_ts:
                    continue
                dt_s = (end_ns - ft) * 1e-9
                dx += last_v * dt_s * math.cos(last_yaw)
                dy += last_v * dt_s * math.sin(last_yaw)
        candidates_x.append(bx + dx)
        candidates_y.append(by + dy)
    if not candidates_x:
        return None
    candidates_x.sort()
    candidates_y.sort()
    n = len(candidates_x)
    mid = n // 2
    mx = candidates_x[mid] if n % 2 == 1 else 0.5 * (candidates_x[mid - 1] + candidates_x[mid])
    my = candidates_y[mid] if n % 2 == 1 else 0.5 * (candidates_y[mid - 1] + candidates_y[mid])
    return mx, my, latest_ts


def registration(fixes, first):
    a = fixes["initial"]["yaw_rad"]
    c,s = math.cos(a),math.sin(a)
    x,y = first["x_m"],first["y_m"]
    e,n = fixes["initial"]["enu_m"]
    return dict(lat_lon=fixes["origin_lat_lon"],offset=[e+c*x-s*y,n+s*x+c*y],
                yaw=a+first["yaw_rad"])


def main():
    check_isolation(os.environ)
    import sys
    sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "scripts" / "phase2"))
    import mission_controller as controller
    from sensor_msgs.msg import NavSatFix, Imu
    from rclpy.qos import qos_profile_sensor_data
    from tf2_ros import Buffer, TransformListener
    from rclpy.time import Time
    from experiments.phase23_minimum_acquisition.run import rotation, stamp
    from collections import deque
    import numpy as np

    root = Path(os.environ["GEOZIGZAG_ARTIFACT_ROOT"])
    origin = json.loads((root/"registration.json").read_text())

    class SensorController(controller.MissionController):
        def __init__(self,*args):
            super().__init__(*args)
            self.tf_buffer = Buffer()
            self.listener = TransformListener(self.tf_buffer, self)
            self.imus = deque(maxlen=250)
            self.fixes = deque(maxlen=8)
            self.ready = False
            self.history = deque(maxlen=150)
            self.motion_history = deque(maxlen=150)
            self.prev_odom_pose = None
            self.trace = (root/"estimate.csv").open("x",buffering=1)
            self.trace.write("stamp_ns,x,y,yaw,fix_age_s,v,w\n")
            self.create_subscription(Imu,"/wildboar_sim/imu/data",self.imu,qos_profile_sensor_data)
            self.create_subscription(NavSatFix,"/wildboar_sim/gnss/fix",self.gps,qos_profile_sensor_data)

        def imu(self,m):
            if m.header.frame_id=="imu_link" and m.orientation_covariance[0]!=-1:
                self.imus.append((stamp(m),rotation(m)))
                if not self.ready:
                    self._update()

        def gps(self,m):
            if m.status.status>=0 and m.header.frame_id=="ublox_rtk_base_link":
                self.fixes.append((stamp(m),measured_xy(origin,m.latitude,m.longitude)))
                self._update()

        def _spin(self, timeout_s=.02):
            super()._spin(timeout_s)
            # Drain sensor callbacks queued during the 20 Hz control sleep.
            for _ in range(48):
                super()._spin(0.)

        def _check_fresh_data(self):
            super()._check_fresh_data()
            if not self.ready:
                self._update()
            controller.require(self.ready,"No fresh GNSS/IMU pose")

        def _on_odom(self,m):
            previous = self.pose
            super()._on_odom(m)
            self.pose = previous
            if self.failure_reason:
                return
            t = stamp(m)
            curr = (
                float(m.pose.pose.position.x),
                float(m.pose.pose.position.y),
                controller.pose_yaw(m.pose.pose.orientation),
            )
            dt_s = (t - self.prev_odom_pose[0]) * 1e-9 if self.prev_odom_pose is not None else 0.0
            v_signed = signed_odom_speed(
                self.prev_odom_pose[1:] if self.prev_odom_pose is not None else None,
                curr,
                dt_s,
            )
            self.prev_odom_pose = (t, *curr)
            self.history.append((t, v_signed))
            self._update()

        def _update(self):
            if self.odom_stamp_ns is None:
                return
            t = self.odom_stamp_ns
            # A callback can arrive out of order across DDS topics. Keep a
            # fused pose only while both contributing sensors remain fresh.
            self.ready = (self.ready and t-self.fix_time<=250000000
                          and t-self.imu_time<=60000000)
            imu = next((v for ts,v in reversed(self.imus) if 0<=t-ts<=60000000),None)
            fix = next(((ts,v) for ts,v in reversed(self.fixes) if 0<=t-ts<=250000000),None)
            if imu is None or fix is None or self.failure_reason:
                return
            if not hasattr(self,"mount"):
                if not all(self.tf_buffer.can_transform("base_link",f,Time()) for f in ("imu_link","ublox_rtk_base_link")):
                    return
                self.mount = rotation(self.tf_buffer.lookup_transform("base_link","imu_link",Time()).transform)
                p = self.tf_buffer.lookup_transform("base_link","ublox_rtk_base_link",Time()).transform.translation
                self.lever = np.array([p.x,p.y,p.z])
            rot = imu @ self.mount.T
            yaw = controller.wrap_angle(math.atan2(rot[1,0],rot[0,0])-origin["yaw"])
            _, _, w = self.last_twist
            vx = self.history[-1][1] if self.history else 0.0
            if not self.motion_history or self.motion_history[-1][0] < t:
                self.motion_history.append((t, vx, yaw))
            c, s = math.cos(origin["yaw"]), math.sin(origin["yaw"])
            base_fixes = []
            for ft, ant_xy in self.fixes:
                if not (0 <= t - ft <= 650_000_000):
                    continue
                imu_f = next((v for ts, v in reversed(self.imus) if 0 <= ft - ts <= 60_000_000), None)
                if imu_f is None and ft == fix[0]:
                    imu_f = imu
                if imu_f is None:
                    continue
                rot_f = imu_f @ self.mount.T
                ef, nf, _ = rot_f @ self.lever
                base_fixes.append((ft, (ant_xy[0] - c * ef - s * nf, ant_xy[1] + s * ef - c * nf)))
            fused = causal_median_xy(t, base_fixes, list(self.motion_history))
            if fused is None:
                return
            x, y, latest_fix_ts = fused
            age = (t - latest_fix_ts) * 1e-9
            if not all(map(math.isfinite,(x,y,yaw))):
                return
            self.pose = dict(x_m=x,y_m=y,yaw_rad=yaw)
            self.fix_time = latest_fix_ts
            self.imu_time = next(ts for ts,v in reversed(self.imus) if v is imu)
            self.ready = True
            self.trace.write(f"{t},{x},{y},{yaw},{age},{vx},{w}\n")

    # Process-local adapter only. No replacement of safety or ARM methods.
    controller.MissionController = SensorController
    return controller.main()


if __name__ == "__main__":
    raise SystemExit(main())
