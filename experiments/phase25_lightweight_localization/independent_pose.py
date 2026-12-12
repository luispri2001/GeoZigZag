"""Experimental pose parents using native ZED or independently observed RTK and IMU."""
from bisect import bisect_left
import math
from pathlib import Path
import sqlite3
import struct
import time

import numpy as np
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message, serialize_message
from rclpy.time import Time
from scipy.spatial.transform import Rotation, Slerp
from sensor_msgs.msg import CameraInfo, Image, Imu
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer

from geozigzag.phase2_gnss_quality import analyze_bag_gnss_quality
from geozigzag.phase2_gnss_trajectory import resolve_antenna_lever_arm_from_bag
from geozigzag.geometry import ll_to_xy
from run import TOPICS


def db_for(bag):
    file, = bag.glob("*.db3")
    return sqlite3.connect(file.as_uri()+"?mode=ro",uri=True)


def stream(db, topic, column="data"):
    assert column in ("data","substr(data,1,12)")
    return db.execute(f"select timestamp,{column} from messages join topics on topics.id=messages.topic_id "
                      "where topics.name=? order by timestamp,messages.id",(topic,))


def stamp(msg):
    return int(msg.header.stamp.sec)*10**9+int(msg.header.stamp.nanosec)


def cdr_stamp(prefix):
    assert prefix[:2]==b"\0\1"
    sec, ns=struct.unpack_from("<iI",prefix,4)
    return sec*10**9+ns


def rot(q):
    return Rotation.from_quat([q.x,q.y,q.z,q.w])


def vector(t):
    return np.array([t.x,t.y,t.z])


def static_only(db):
    tf=Buffer()
    for _,raw in stream(db,TOPICS["tf_static"]):
        for edge in deserialize_message(raw,TFMessage).transforms:
            assert not ({edge.header.frame_id,edge.child_frame_id}&{"odom","map","earth","world","local_enu"})
            tf.set_transform_static(edge,"calibration-only")
    return tf


def mount(tf,parent,child):
    value=tf.lookup_transform(parent,child,Time()).transform
    return rot(value.rotation),vector(value.translation)


def odom_record(t,received,position,rotation,child="base_link"):
    out=Odometry()
    out.header.frame_id="odom"
    out.header.stamp.sec,out.header.stamp.nanosec=divmod(t,10**9)
    out.child_frame_id=child
    p=out.pose.pose.position
    p.x,p.y,p.z=map(float,position)
    q=out.pose.pose.orientation
    q.x,q.y,q.z,q.w=map(float,rotation.as_quat())
    return received,serialize_message(out)


def bracket(stamps,t,max_gap):
    k=bisect_left(stamps,t)
    if k<len(stamps) and stamps[k]==t:
        return k,k,0.
    if not 0<k<len(stamps) or stamps[k]-stamps[k-1]>max_gap:
        return None
    return k-1,k,(t-stamps[k-1])/(stamps[k]-stamps[k-1])


def position_at(samples,stamps,t):
    pair=bracket(stamps,t,100_000_000)
    if pair is None:
        return None
    i,j,f=pair
    a,b=samples[i],samples[j]
    r=a[3] if i==j else Slerp([0.,1.],Rotation.concatenate([a[3],b[3]]))([f])[0]
    return (1-f)*a[2]+f*b[2],r


def depth_xyz(msg,info):
    code={"32FC1":"f4","16UC1":"u2"}[msg.encoding]
    dtype=np.dtype((">" if msg.is_bigendian else "<")+code)
    depth=np.frombuffer(msg.data,dtype).reshape(msg.height,msg.step//dtype.itemsize)[:,:msg.width][::4,::4]
    depth=depth.astype(float)*(0.001 if code=="u2" else 1.)
    rr,cc=np.where(np.isfinite(depth)&(depth>.25)&(depth<3.5))
    z=depth[rr,cc]
    return np.column_stack(((cc*4-info.k[2])*z/info.k[0],(rr*4-info.k[5])*z/info.k[4],z))


def ground_plane(points, center, key):
    # Restrict the search to plausible ground below the optical center.
    points=points[(points[:,2]>center[2]-.65)&(points[:,2]<center[2]-.10)]
    if len(points)<100:
        return None
    rng=np.random.default_rng(key)
    triplets=points[rng.integers(0,len(points),size=(192,3))]
    normals=np.cross(triplets[:,1]-triplets[:,0],triplets[:,2]-triplets[:,0])
    norm=np.linalg.norm(normals,axis=1)
    valid=norm>1e-8
    if not valid.any():
        return None
    normals=normals[valid]/norm[valid,None]
    origins=triplets[valid,0]
    valid=np.abs(normals[:,2])>math.cos(math.radians(12))
    normals,origins=normals[valid],origins[valid]
    if not len(normals):
        return None
    residual=np.abs(points@normals.T-np.sum(origins*normals,axis=1))
    idx=int(np.argmax(np.sum(residual<.025,axis=0)))
    inside=points[residual[:,idx]<.025]
    if len(inside)<max(100,.22*len(points)):
        return None
    centroid=inside.mean(axis=0)
    _,_,vectors=np.linalg.svd(inside-centroid,full_matrices=False)
    n=vectors[-1]*(1 if vectors[-1,2]>0 else -1)
    if n[2]<math.cos(math.radians(12)):
        return None
    intercept=float(n@centroid)
    return n,intercept,len(inside),len(points),float(n@center-intercept)


def zed_ground(original,derived):
    started=time.perf_counter()
    attempts=[]
    with db_for(original) as source, db_for(derived) as clean:
        tf=static_only(clean)
        native=[]
        child=None
        for received,raw in stream(source,TOPICS["zed_odom"]):
            msg=deserialize_message(raw,Odometry)
            assert msg.header.frame_id=="odom"
            child=child or msg.child_frame_id
            assert msg.child_frame_id==child
            native.append((stamp(msg),received,vector(msg.pose.pose.position),rot(msg.pose.pose.orientation)))
        native.sort(key=lambda x:x[0])
        times=[r[0] for r in native]
        assert len(set(times))==len(times)
        camera,cam_offset=mount(tf,child,"zed_left_camera_frame_optical")
        body,body_offset=mount(tf,child,"base_link")
        calibration={stamp(info):info for _,raw in stream(clean,TOPICS["depth_info"])
                     for info in (deserialize_message(raw,CameraInfo),)}
        rgb_cal={stamp(info):info for _,raw in stream(clean,TOPICS["rgb_info"])
                 for info in (deserialize_message(raw,CameraInfo),)}
        planes=[]
        first=None
        for _,raw in stream(clean,TOPICS["depth"]):
            msg=deserialize_message(raw,Image)
            t=stamp(msg)
            first=t if first is None else first
            if t-first>2_000_000_000 or len(attempts)>=10:
                break
            if attempts and t-attempts[-1]["stamp_ns"]<120_000_000:
                continue
            pose=position_at(native,times,t)
            if pose is None or t not in calibration or t not in rgb_cal:
                continue
            d,r=calibration[t],rgb_cal[t]
            if ((d.width,d.height,d.header.frame_id,list(d.k)) !=
                    (r.width,r.height,r.header.frame_id,list(r.k))
                    or d.header.frame_id!=msg.header.frame_id):
                continue
            position,orientation=pose
            opt_center=position+orientation.apply(cam_offset)
            points=(orientation*camera).apply(depth_xyz(msg,d))+opt_center
            plane=ground_plane(points,opt_center,t)
            attempts.append({"stamp_ns":t,"fit":None if plane is None else
                {"normal":plane[0].tolist(),"intercept_m":plane[1],"inliers":plane[2],
                 "eligible_points":plane[3],"camera_ground_height_m":plane[4]}})
            if plane is not None:
                planes.append(plane)
    diagnostic={"initial_depth_plane_attempts":attempts,"native_pose_count":len(native),
                "native_pose_child":child,"external_pose_tf_used":False,"max_interpolation_gap_s":.10}
    if len(planes)<3:
        return [],diagnostic|{"status":"UNOBSERVED_GROUND_PLANE","pose_compute_s":time.perf_counter()-started}
    normal=np.median([p[0] for p in planes],axis=0)
    normal/=np.linalg.norm(normal)
    origin=native[0][2]
    heights=np.array([p[1]-p[0]@origin for p in planes])
    z0=float(np.median(heights))
    max_normal_error=max(math.degrees(math.acos(float(np.clip(normal@p[0],-1,1)))) for p in planes)
    disagreement=float(np.max(abs(heights-z0)))
    diagnostic.update(ground_normal_native=normal.tolist(),ground_relative_origin_m=z0,
                      max_plane_disagreement_m=disagreement,max_normal_disagreement_deg=max_normal_error)
    if disagreement>.075 or max_normal_error>6:
        return [],diagnostic|{"status":"INCONSISTENT_GROUND","pose_compute_s":time.perf_counter()-started}
    # Minimal up-axis rotation preserves the local yaw gauge up to leveling.
    up=np.array([0.,0.,1.])
    axis=np.cross(normal,up)
    theta=math.atan2(np.linalg.norm(axis),normal@up)
    leveling=Rotation.from_rotvec(axis/np.linalg.norm(axis)*theta) if theta else Rotation.identity()
    poses=[]
    for t,received,position,orientation in native:
        base=position+orientation.apply(body_offset)
        position_new=leveling.apply(base-origin)-up*z0
        poses.append(odom_record(t,received,position_new,leveling*orientation*body))
    return poses,diagnostic|{"status":"GROUNDED_NATIVE_ZED",
                            "pose_compute_s":time.perf_counter()-started,
                            "estimated_initial_base_height_m":float(
                                (leveling.apply(native[0][3].apply(body_offset))-up*z0)[2])}


def yaw_fit(blocks):
    if len(blocks)<8:
        return {"status":"INSUFFICIENT_NONSTATIONARY_BLOCKS"}
    a=np.asarray([complex(*r["imu_delta_v_mps"]) for r in blocks])
    b=np.asarray([complex(*r["rtk_delta_v_mps"]) for r in blocks])
    # Interleaved, disjoint one-second blocks; compare yaw and residual on
    # both sets, so agreement cannot be explained by refitting test blocks.
    def fit(x,y):
        return float(np.angle(np.sum(x.conj()*y)))
    train=np.arange(len(a))%2==0
    yaw=fit(a[train],b[train])
    test_yaw=fit(a[~train],b[~train])
    mse=float(np.sqrt(np.mean(abs(np.exp(1j*yaw)*a[~train]-b[~train])**2)))
    scale=float(np.sqrt(np.mean(abs(b[~train])**2)))
    diff=abs(math.degrees(math.remainder(yaw-test_yaw,math.tau)))
    ratio=mse/scale
    return {"status":"HELDOUT_YAW_ACCEPTED" if diff<=10 and ratio<=.5 else "HELDOUT_YAW_UNRELIABLE",
            "train_yaw_correction_deg":math.degrees(yaw),"heldout_yaw_correction_deg":math.degrees(test_yaw),
            "heldout_yaw_difference_deg":diff,"heldout_delta_velocity_rmse_mps":mse,
            "heldout_delta_velocity_normalized_rmse":ratio}


def centered_yaw_diagnostic(blocks):
    """Test whether one training-only acceleration bias explains the residual."""
    if len(blocks)<8:
        return {"status":"INSUFFICIENT_NONSTATIONARY_BLOCKS"}
    a=np.asarray([complex(*r["imu_delta_v_mps"]) for r in blocks])
    b=np.asarray([complex(*r["rtk_delta_v_mps"]) for r in blocks])
    train=np.arange(len(a))%2==0
    def rotation(x,y):
        return float(np.angle(np.sum((x-x.mean()).conj()*(y-y.mean()))))
    yaw=rotation(a[train],b[train])
    test_yaw=rotation(a[~train],b[~train])
    offset=b[train].mean()-np.exp(1j*yaw)*a[train].mean()
    predicted=offset+np.exp(1j*yaw)*a[~train]
    ratio=float(np.sqrt(np.mean(abs(predicted-b[~train])**2)/np.mean(abs(b[~train])**2)))
    delta=abs(math.degrees(math.remainder(yaw-test_yaw,math.tau)))
    return {"heldout_yaw_difference_deg":delta,"heldout_delta_velocity_normalized_rmse":ratio,
            "status":"DIAGNOSTIC_ONLY","meets_original_yaw_test":delta<=10 and ratio<=.5}


def rtk_imu_preflight(derived):
    started=time.perf_counter()
    quality,epochs=analyze_bag_gnss_quality(derived,config={"topics":TOPICS})
    fixed=[e for e in epochs if e["accepted"] and e["tier"]=="rtk_fixed" and e["alt_m"] is not None]
    with db_for(derived) as db:
        tf=static_only(db)
        imu=[]
        for _,raw in stream(db,TOPICS["imu"]):
            msg=deserialize_message(raw,Imu)
            if msg.orientation_covariance[0]==-1:
                continue
            q=np.array([msg.orientation.x,msg.orientation.y,msg.orientation.z,msg.orientation.w])
            if not np.isfinite(q).all() or not .5<=np.linalg.norm(q)<=1.5:
                continue
            body_to_imu,_=mount(tf,"base_link",msg.header.frame_id)
            r=rot(msg.orientation)
            imu.append((stamp(msg),r.apply(vector(msg.linear_acceleration))[:2],r*body_to_imu.inv()))
        raw_stamps=sorted({cdr_stamp(raw) for _,raw in stream(db,TOPICS["depth"],"substr(data,1,12)")})
    fixed.sort(key=lambda e:e["timestamp_ns"])
    times=[e["timestamp_ns"] for e in fixed]
    imu.sort(key=lambda r:r[0])
    it=[r[0] for r in imu]
    blocks=[]
    i=0
    while i<len(fixed):
        j=bisect_left(times,times[i]+1_000_000_000)
        if j>=len(fixed):
            break
        t1,t2=times[i],times[j]
        p,q=bisect_left(it,t1),bisect_left(it,t2)
        vel1,vel2=fixed[i]["vel_enu_mps"],fixed[j]["vel_enu_mps"]
        if (vel1 is not None and vel2 is not None and .95<=(t2-t1)/1e9<=1.2
                and q-p>=20 and max(np.diff(times[i:j+1]),default=0)<=350_000_000
                and max(np.diff(it[p:q]),default=0)<=50_000_000
                and it[p]-t1<=30_000_000 and t2-it[q-1]<=30_000_000):
            dv=np.array(vel2[:2])-np.array(vel1[:2])
            x=np.trapz(np.array([r[1] for r in imu[p:q]]),x=(np.array(it[p:q])-t1)/1e9,axis=0)
            if np.linalg.norm(dv)>=.12 and np.linalg.norm(x)>=.06:
                blocks.append({"start_ns":t1,"end_ns":t2,"imu_delta_v_mps":x.tolist(),
                               "rtk_delta_v_mps":dv.tolist()})
        i=j
    attempt=yaw_fit(blocks)
    heading=[e for e in fixed if e["valid_vehicle_heading_deg_cw_north"] is not None]
    origin=(fixed[0]["lat_deg"],fixed[0]["lon_deg"]) if fixed else None
    positions=[]
    for epoch in fixed:
        xy=ll_to_xy(epoch["lat_deg"],epoch["lon_deg"],*origin)
        positions.append({"stamp_ns":epoch["timestamp_ns"],"east_m":float(xy[0]),"north_m":float(xy[1]),
                          "antenna_altitude_delta_m":epoch["alt_m"]-fixed[0]["alt_m"]})
    diagnostic={"accepted_fixed":len(fixed),"valid_vehicle_heading_epochs":len(heading),
                "imu_sample_count":len(imu),"depth_frames":len(raw_stamps),
                "depth_with_fixed_bracket_0_10s":sum(bracket(times,t,100_000_000) is not None for t in raw_stamps),
                "depth_with_fixed_bracket_0_35s":sum(bracket(times,t,350_000_000) is not None for t in raw_stamps),
                "depth_after_last_fixed_s":max(0,(raw_stamps[-1]-times[-1])/1e9) if times else None,
                "lever_arm":resolve_antenna_lever_arm_from_bag(derived),"gnss_counts":quality["counts"],
                "inertial_heading_fit":attempt,"fit_blocks":blocks,
                "constant_bias_heading_diagnostic":centered_yaw_diagnostic(blocks),
                "position_only_origin_wgs84":origin,"position_only_fixed_track":positions}
    # A reliable independent heading does not by itself give a dense pose
    # stream at the existing 100 ms interpolate-or-reject limit.
    if diagnostic["depth_with_fixed_bracket_0_10s"]==0 or (
            not heading and attempt["status"]!="HELDOUT_YAW_ACCEPTED"):
        return [],diagnostic|{"status":"NO_VALID_HEADING_AND_SYNCHRONIZED_DENSE_POSE"
                                      if not heading and attempt["status"]!="HELDOUT_YAW_ACCEPTED"
                                      else "NO_DENSE_POSITION_SUPPORT",
                             "pose_compute_s":time.perf_counter()-started}
    return [],diagnostic|{"status":"DIRECT_POSE_REQUIRES_INDEPENDENT_VERTICAL_REFERENCE",
                         "pose_compute_s":time.perf_counter()-started}
