"""Summarize dispersion in one historical stationary-labelled bag. No ROS graph."""
import sqlite3
from contextlib import closing
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from .replay import csv_out, DATA
from geozigzag.geometry import ll_to_xy

BAG = Path.home()/'.local/share/geozigzag/phase2/rosbags/wildboar2/geozigzag_static_20261210_124935'


def summary(bag=BAG):
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import NavSatFix, Imu
    rows = []
    db, = bag.glob('*.db3')
    with closing(sqlite3.connect(db.as_uri()+'?mode=ro&immutable=1',uri=True)) as con:
        for topic,kind in [('fix',NavSatFix),('imu',Imu),('navheading',Imu)]:
            msgs = [deserialize_message(blob,kind) for blob, in con.execute(
                'SELECT data FROM messages JOIN topics ON topics.id=messages.topic_id '
                'WHERE topics.name=? ORDER BY timestamp',('/wildboar2/'+topic,))]
            values,times,sigmas = [],[],[]
            for m in msgs:
                if topic=='fix':
                    if m.status.status<0 or not np.isfinite(m.latitude+m.longitude):
                        continue
                    values.append([m.latitude,m.longitude])
                    if m.position_covariance_type:
                        sigmas.append(np.sqrt(max(m.position_covariance[0],m.position_covariance[4])))
                else:
                    q=m.orientation
                    vec=[q.x,q.y,q.z,q.w]
                    if m.orientation_covariance[0]<0 or not np.isfinite(vec).all() or np.linalg.norm(vec)<.99:
                        continue
                    values.append(Rotation.from_quat(vec).as_euler('xyz')[2])
                times.append(m.header.stamp.sec+m.header.stamp.nanosec*1e-9)
            row=dict(bag=bag.name,topic=topic,total=len(msgs),valid=len(values))
            if len(values)>2:
                if topic=='fix':
                    xy=np.array([ll_to_xy(*x,*values[0]) for x in values])
                    v=xy[:,0]
                    row.update(radial_p95_m=np.percentile(np.linalg.norm(xy-np.median(xy,axis=0),axis=1),95),
                               reported_sigma_m=np.median(sigmas) if sigmas else None)
                else:
                    v=np.degrees(np.unwrap(values))
                row.update(duration_s=times[-1]-times[0],max_gap_s=max(np.diff(times)),
                           east_or_yaw_sd=np.std(v,ddof=1),
                           lag1=np.corrcoef(v[1:],v[:-1])[0,1] if np.std(v)>1e-12 else None)
            rows.append(row)
    return rows


if __name__=='__main__':
    csv_out(DATA/'stationary.csv',summary())
