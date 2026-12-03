import builtins
import math
import os
import numpy as np
import omni.usd
from pxr import Gf, UsdGeom
from isaacsim.sensors.physx import _range_sensor
from isaacsim.util.debug_draw import _debug_draw

try:
    from omni.isaac.dynamic_control import _dynamic_control
except ImportError:
    from isaacsim.core.dynamics import _dynamic_control

NPZ_NAME = os.environ.get("AMR_SCAN_LOG_NAME") or "scan_log.npz"   # virtual_driving.py --scan-height 가 정함
ROBOT = "/World/simplerobot"
FRONT_LIDAR = ROBOT + "/front_sensor/Lidar"


def _output_dir():
    """Where scan/route files go.

    AMR_MAP_OUTPUT_DIR is set by virtual_driving.py; when the scene is opened by
    hand instead, fall back to the folder of the open USD file.
    """
    out = os.environ.get("AMR_MAP_OUTPUT_DIR")
    if not out:
        layer = omni.usd.get_context().get_stage().GetRootLayer()
        out = os.path.dirname(layer.realPath) if layer.realPath else os.getcwd()
    os.makedirs(out, exist_ok=True)
    return out

def setup(db: og.Database):
    builtins._pc_map = set()
    builtins._scan_log = []      # (pose_x, pose_y, yaw, points_robot_frame, sensor_x, sensor_y)
    builtins._lidar_frame = 0
    builtins._dc_lidar = _dynamic_control.acquire_dynamic_control_interface()
    _debug_draw.acquire_debug_draw_interface().clear_points()

    # LiDARs to read: amr:lidarPaths on the robot (robots/build_robot.py writes it,
    # e.g. front + rear scanner); older robots have only the front one.
    stage = omni.usd.get_context().get_stage()
    robot = stage.GetPrimAtPath(ROBOT)
    paths = []
    attr = robot.GetAttribute("amr:lidarPaths") if robot and robot.IsValid() else None
    if attr and attr.IsValid() and attr.Get():
        paths = [str(p) for p in attr.Get()]
    if not paths:
        paths = [FRONT_LIDAR]
    to_robot = UsdGeom.Xformable(robot).ComputeLocalToWorldTransform(0).GetInverse()
    lidars = []
    for path in paths:
        prim = stage.GetPrimAtPath(path)
        if not prim or not prim.IsValid() or not prim.IsActive():
            continue
        rel = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(0) * to_robot
        off = rel.ExtractTranslation()
        ahead = rel.TransformDir(Gf.Vec3d(1, 0, 0))
        yaw_l = math.atan2(ahead[1], ahead[0])
        rmin = prim.GetAttribute("minRange").Get() or 0.0
        rmax = prim.GetAttribute("maxRange").Get() or 100.0
        lidars.append((path, float(off[0]), float(off[1]), math.cos(yaw_l), math.sin(yaw_l),
                       float(rmin), float(rmax)))
        db.log_warning("LIDAR " + path + " at (%.3f, %.3f), yaw %.1f deg" % (off[0], off[1], math.degrees(yaw_l)))
    builtins._lidars = lidars
    builtins._lidar_off = (lidars[0][1], lidars[0][2]) if lidars else (0.0, 0.0)

    # RTX LiDAR (robots/build_robot.py 의 rtx_lidar): amr:rtxLidarPaths 가 있으면 각 PhysX LiDAR
    # 자리의 RTX 센서 점을 대신 기록한다. 점은 센서 좌표계(transformPoints=False)로 받는다.
    builtins._rtx = {}
    ra = robot.GetAttribute("amr:rtxLidarPaths") if robot and robot.IsValid() else None
    rtx_paths = [str(p) for p in ra.Get()] if ra and ra.IsValid() and ra.Get() else []
    if rtx_paths:
        import omni.replicator.core as rep
        for k, rp_path in enumerate(rtx_paths):
            parent = rp_path.rsplit("/", 1)[0]
            if not stage.GetPrimAtPath(rp_path).IsValid() or not any(l[0] == parent for l in lidars):
                db.log_warning("RTX LIDAR skipped (no prim / no PhysX parent): " + rp_path)
                continue
            rprod = rep.create.render_product(rp_path, [1, 1], name="rtx_scan_%d" % k)
            an = rep.AnnotatorRegistry.get_annotator("RtxSensorCpuIsaacCreateRTXLidarScanBuffer")
            an.initialize(transformPoints=False)
            an.attach([rprod])
            builtins._rtx[parent] = an
            db.log_warning("RTX LIDAR " + rp_path + " -> logging RTX points for " + parent)
    builtins._rtx_counts = {}

    # 3D RTX LiDAR (amr:rtx3dPaths): 점을 로봇 좌표 xy + 바닥 기준 높이 z 로 따로 기록 -> <로그>_3d.npz
    builtins._rtx3d = []
    builtins._scan_log3 = []
    xa = robot.GetAttribute("amr:rtx3dPaths") if robot and robot.IsValid() else None
    for k, p3 in enumerate([str(p) for p in xa.Get()] if xa and xa.IsValid() and xa.Get() else []):
        prim3 = stage.GetPrimAtPath(p3)
        if not prim3 or not prim3.IsValid():
            continue
        import omni.replicator.core as rep
        rel = UsdGeom.Xformable(prim3).ComputeLocalToWorldTransform(0) * to_robot
        off3 = np.array(rel.ExtractTranslation(), dtype=np.float64)
        rot3 = np.array(rel.ExtractRotationMatrix(), dtype=np.float64)      # 행벡터: p_robot = p_sensor @ rot3 + off3
        rprod = rep.create.render_product(p3, [1, 1], name="rtx3d_%d" % k)
        an = rep.AnnotatorRegistry.get_annotator("RtxSensorCpuIsaacCreateRTXLidarScanBuffer")
        an.initialize(transformPoints=False)
        an.attach([rprod])
        builtins._rtx3d.append((p3, an, off3, rot3))
        try:                                       # 화면에 3D 점을 실시간으로 그림 (보기용)
            w3 = rep.writers.get("RtxLidarDebugDrawPointCloudBuffer")
            w3.attach([rprod])
        except Exception as e:
            db.log_warning("RTX 3D debug draw unavailable: " + str(e)[:120])
        db.log_warning("RTX 3D LIDAR " + p3 + " at (%.2f, %.2f, %.2f)" % tuple(off3))

    # Robot footprint (amr:length / amr:width from robots/build_robot.py): returns
    # that land on the robot's own body are dropped before logging.
    half = None
    if robot and robot.IsValid():
        la, wa = robot.GetAttribute("amr:length"), robot.GetAttribute("amr:width")
        if la and la.IsValid() and la.Get() and wa and wa.IsValid() and wa.Get():
            half = (float(la.Get()) / 2 + 0.03, float(wa.Get()) / 2 + 0.03)
    builtins._robot_half = half
    db.log_warning("LIDAR self-filter box: " + str(half))

def cleanup(db: og.Database):
    pass

def compute(db: og.Database):
    lidar_if = _range_sensor.acquire_lidar_sensor_interface()
    draw = _debug_draw.acquire_debug_draw_interface()
    dc = builtins._dc_lidar

    art = dc.get_articulation("/World/simplerobot")
    if art == _dynamic_control.INVALID_HANDLE:
        return True

    root = dc.get_articulation_root_body(art)

    avel = dc.get_rigid_body_angular_velocity(root)
    if abs(float(avel.z)) > 0.3:
        builtins._lidar_frame += 1
        return True

    pose = dc.get_rigid_body_pose(root)
    rx, ry = pose.p.x, pose.p.y
    q = pose.r
    yaw = np.arctan2(2.0 * (q.w * q.z + q.x * q.y),
                     1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    cos_y = np.cos(yaw)
    sin_y = np.sin(yaw)
    half = getattr(builtins, "_robot_half", None)
    log_now = builtins._lidar_frame % 10 == 0       # every 10th frame to limit size

    for path, ox, oy, c, s, rmin, rmax in builtins._lidars:
        an = builtins._rtx.get(path)
        if an is not None:
            try:
                d = an.get_data()
            except Exception:
                d = None
            pc = d.get("data") if isinstance(d, dict) else None
            if pc is None or len(pc) == 0:
                continue
            n_rtx = builtins._rtx_counts.get(path, 0)
            if n_rtx < 3:                                  # 처음 몇 번은 점 개수를 콘솔에 남김
                db.log_warning("RTX SCAN " + path + ": " + str(len(pc)) + " pts")
            builtins._rtx_counts[path] = n_rtx + 1
        else:
            pc = lidar_if.get_point_cloud_data(path)
            if pc is None or len(pc) == 0:
                continue
        pts = np.array(pc, dtype=np.float64).reshape(-1, 3)
        # drop no-return beams (reported at max range) and too-close returns
        rng = np.hypot(pts[:, 0], pts[:, 1])
        pts = pts[(rng < rmax * 0.995) & (rng > rmin)]
        # LiDAR frame -> robot frame (mounting position and direction)
        bx = c * pts[:, 0] - s * pts[:, 1] + ox
        by = s * pts[:, 0] + c * pts[:, 1] + oy
        if half is not None:                       # returns on the robot's own body
            keep = ~((np.abs(bx) <= half[0]) & (np.abs(by) <= half[1]))
            bx, by = bx[keep], by[keep]
        if len(bx) == 0:
            continue

        # raw scan with pose: robot-frame points + this LiDAR's origin
        if log_now:
            builtins._scan_log.append((float(rx), float(ry), float(yaw),
                                       np.column_stack([bx, by]).astype(np.float32), ox, oy))

        wx = bx * cos_y - by * sin_y + rx
        wy = bx * sin_y + by * cos_y + ry

        new_pts = []
        for i in range(len(wx)):
            key = (round(wx[i] / 0.05), round(wy[i] / 0.05), 0)
            if key not in builtins._pc_map:
                builtins._pc_map.add(key)
                new_pts.append((key[0] * 0.05, key[1] * 0.05, 0.0))

        if new_pts:
            draw.draw_points(new_pts,
                             [(0.9, 0.9, 0.9, 1.0)] * len(new_pts),
                             [3.0] * len(new_pts))

    if builtins._rtx3d and builtins._lidar_frame % 30 == 0:
        for p3, an, off3, rot3 in builtins._rtx3d:
            try:
                d = an.get_data()
            except Exception:
                d = None
            pc = d.get("data") if isinstance(d, dict) else None
            if pc is None or len(pc) == 0:
                continue
            P = np.asarray(pc, dtype=np.float64).reshape(-1, 3) @ rot3 + off3
            zf = P[:, 2] + float(pose.p.z)                     # 바닥(z=0) 기준 높이
            keep = (zf > 0.02) & (zf < 2.5)
            if half is not None:
                keep &= ~((np.abs(P[:, 0]) <= half[0]) & (np.abs(P[:, 1]) <= half[1]))
            Q = np.column_stack([P[keep, 0], P[keep, 1], zf[keep]])
            if len(Q) == 0:
                continue
            _, idx = np.unique(np.round(Q / 0.05).astype(np.int32), axis=0, return_index=True)
            Q = Q[np.sort(idx)].astype(np.float32)
            if len(builtins._scan_log3) < 3:
                db.log_warning("RTX 3D SCAN: %d raw -> %d kept pts, z %.2f..%.2f m" % (len(P), len(Q), Q[:, 2].min(), Q[:, 2].max()))
            builtins._scan_log3.append((float(rx), float(ry), float(yaw), Q))
    builtins._lidar_frame += 1
    if builtins._lidar_frame % 500 == 0 and builtins._scan_log3:
        L3 = builtins._scan_log3
        np.savez_compressed(os.path.join(_output_dir(), NPZ_NAME.replace(".npz", "_3d.npz")),
                            poses=np.array([e[:3] for e in L3], dtype=np.float32),
                            counts=np.array([len(e[3]) for e in L3], dtype=np.int32),
                            points=np.concatenate([e[3] for e in L3], axis=0))   # 로봇 좌표 x, y + 바닥 기준 z
        db.log_warning("SCAN LOG 3D saved: " + str(len(L3)) + " scans")
    if builtins._lidar_frame % 500 == 0 and len(builtins._scan_log) > 0:
        log = builtins._scan_log
        poses = np.array([(e[0], e[1], e[2]) for e in log], dtype=np.float32)
        counts = np.array([len(e[3]) for e in log], dtype=np.int32)
        allpts = np.concatenate([e[3] for e in log], axis=0)
        sensor_xy = np.array([(e[4], e[5]) for e in log], dtype=np.float32)
        np.savez_compressed(os.path.join(_output_dir(), NPZ_NAME),
                            poses=poses,
                            counts=counts,
                            points=allpts,              # robot frame
                            sensor_xy=sensor_xy,        # LiDAR origin per scan, robot frame
                            lidar_offset=np.array(builtins._lidar_off, dtype=np.float32))
        db.log_warning("SCAN LOG saved: " + str(len(poses)) + " scans, " + str(len(allpts)) + " pts")

    return True