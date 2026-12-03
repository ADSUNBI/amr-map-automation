"""로봇 사양(robot.json) -> Isaac Sim 로봇 USD.

템플릿(robots/mobile.usd: 차체, 바퀴 4개, 센서, 주행·스캔 그래프)을 복사해서
치수와 센서만 사양대로 바꾼다. 물리 관절(바퀴, 센서 고정)의 기준점도 새 치수에 맞춰
다시 계산하므로, 크기를 바꿀 때는 USD 를 손으로 고치지 말고 이 스크립트를 쓴다.

바꾸는 것
  차체      길이·폭·높이, 바닥 간격
  바퀴      반지름·폭·위치 (앞뒤 간격, 옆 여유)
  LiDAR     위치(x, y, 높이), 방향, 수평 시야·분해능, 거리 범위. 한 평면 스캐너로 설정
  LiDAR 2   (선택, robot.json 의 lidar2) 두 번째 스캐너. 높이·시야·거리는 LiDAR 와 같고
            위치·방향만 따로. front_sensor/LidarRear 로 만들고, 스캔 스크립트가 읽을
            LiDAR 목록을 로봇 prim 의 amr:lidarPaths 에 적는다
  주행 값   최고 속도·가속·회전 속도, 바퀴 반지름·좌우 간격 -> 로봇 prim 의 amr:param:*
            (robots/scripts 주행 스크립트가 시작할 때 읽음)
  치수 기록 amr:length/width/height/lidarHeight/robotRadius -> virtual_mapping.py 가
            맵핑 경로 계산(로봇 반경, 몸체 높이, LiDAR 높이)에 그대로 씀
  겉모양    (선택, robot.json 의 visual.urdf) URDF 의 visual 메시(STL)를 한 USD
            (<name>_visual.usdc)로 묶어 /World/simplerobot/visual_model 에 붙이고, 상자 차체·바퀴는
            숨긴다. 물리(충돌·관절·주행)는 상자 로봇 그대로라 주행·스캔 스크립트는 바꿀 필요 없음.
            PhysX LiDAR 는 충돌체만 보므로 겉모양 메시는 스캔에 안 잡힌다. 겉모양 바퀴는 돌지 않음.

사용 (Isaac Sim 폴더에서)
  python.bat robots/build_robot.py                          # robots/tr_amr/robot.json
  python.bat robots/build_robot.py robots/other/robot.json
  python.bat robots/build_robot.py robots/special_amr/robot.json   # STEP 에서 만든 AMR 겉모양
"""
import argparse
import json
import math
import os
import shutil
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, ".."))
sys.path.insert(0, ROOT)
import map_builder as mb  # noqa: E402

ROBOT = "/World/simplerobot"
LIDAR = ROBOT + "/front_sensor/Lidar"
LIDAR2 = ROBOT + "/front_sensor/LidarRear"
LIDAR2_MOUNT = ROBOT + "/front_sensor/rear_mount"
WHEELS = {"front_left": (1, 1), "front_right": (1, -1), "rear_left": (-1, 1), "rear_right": (-1, -1)}


def _set_op(prim, op_name, value):
    a = prim.GetAttribute(f"xformOp:{op_name}")
    if not a or not a.IsValid():
        raise SystemExit(f"{prim.GetPath()} 에 xformOp:{op_name} 이 없습니다 - 템플릿 구조 확인")
    a.Set(value)


DEFAULT_SPEC = os.path.join(HERE, "tr_amr", "robot.json")


def _place_lidar(prim, l, x, y, yaw_deg, lz):
    """LiDAR prim 위치·방향과 한 평면 스캐너 설정 (l: robot.json 의 lidar)."""
    from pxr import Gf
    _set_op(prim, "translate", Gf.Vec3d(x, y, lz))
    yaw = math.radians(yaw_deg)
    _set_op(prim, "orient", Gf.Quatd(math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)))
    for k, v in (("horizontalFov", l["horizontal_fov"]), ("horizontalResolution", l["horizontal_resolution"]),
                 ("minRange", l["min_range"]), ("maxRange", l["max_range"]),
                 ("verticalFov", 1.0), ("verticalResolution", 1.0)):   # 한 평면 스캐너
        prim.GetAttribute(k).Set(float(v))



def _attach_sensor_asset(st, holder_path, asset, lidar_name=None):
    """센서 에셋(외관 + RTX LiDAR)을 holder_path 에 참조로 붙이고, 에셋 루트 자세는 항등으로 덮어쓴다.
    외관의 충돌은 끈다. 반환: 에셋 안 RTX LiDAR prim 경로."""
    from pxr import Usd, UsdGeom, UsdPhysics
    holder = st.DefinePrim(holder_path, "Xform")
    holder.GetReferences().ClearReferences()
    holder.GetReferences().AddReference(asset)
    for op in UsdGeom.Xformable(holder).GetOrderedXformOps():
        v = op.Get()
        if v is None:
            continue
        n = op.GetOpName()
        if "orient" in n:
            op.Set(type(v)(1.0, 0.0, 0.0, 0.0))
        elif "scale" in n:
            op.Set(type(v)(1.0, 1.0, 1.0))
        elif "translate" in n or "rotate" in n:
            op.Set(type(v)(0.0, 0.0, 0.0))
    found = None
    for q in Usd.PrimRange(holder):
        if q.HasAPI(UsdPhysics.CollisionAPI):
            UsdPhysics.CollisionAPI(q).CreateCollisionEnabledAttr().Set(False)
        st_attr = q.GetAttribute("cameraSensorType")
        if (lidar_name and q.GetName() == lidar_name) or (st_attr.IsValid() and st_attr.Get() == "lidar"):
            found = found or q
    if found is None:
        raise SystemExit(f"{asset} 안에서 RTX LiDAR prim 을 못 찾음 - 경로 확인")
    return str(found.GetPath())


# ---------------------------------------------------------------- URDF 겉모양 -> USD

VISUAL_ROOT = "/Visual"


def _read_stl(path):
    """STL(바이너리/ASCII) -> (삼각형 수 x 3, 3) float32 꼭짓점."""
    import numpy as np
    data = open(path, "rb").read()
    if len(data) >= 84:
        n = int(np.frombuffer(data, "<u4", 1, 80)[0])
        if 84 + 50 * n == len(data):
            rec = np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
            return np.frombuffer(data, rec, n, 84)["v"].astype(np.float32)
    import re
    nums = re.findall(rb"vertex\s+(\S+)\s+(\S+)\s+(\S+)", data)
    if not nums:
        raise SystemExit(f"STL 을 읽을 수 없습니다: {path}")
    return np.array(nums, dtype=np.float32).reshape(-1, 3, 3)


def _origin_matrix(el):
    """URDF <origin xyz rpy> -> 4x4 (없으면 단위 행렬)."""
    import numpy as np
    m = np.eye(4)
    if el is None:
        return m
    x, y, z = (float(v) for v in el.get("xyz", "0 0 0").split())
    r, p, yw = (float(v) for v in el.get("rpy", "0 0 0").split())
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(yw), math.sin(yw)
    m[:3, :3] = [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                 [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                 [-sp, cp * sr, cp * cr]]
    m[:3, 3] = (x, y, z)
    return m


def _visual_inputs(urdf):
    """URDF 와 그 안의 visual 메시 파일 목록 (다시 만들지 판단용)."""
    import xml.etree.ElementTree as ET
    base = os.path.dirname(urdf)
    files = [urdf]
    for mesh in ET.parse(urdf).getroot().iter("mesh"):
        fn = mesh.get("filename", "")
        if fn.startswith("package://"):
            fn = fn.split("://", 1)[1].split("/", 1)[1]
        files.append(os.path.join(base, fn))
    return files


def build_visual_usd(urdf, out, force=False):
    """URDF 의 visual 메시를 base_link 좌표로 합쳐 USD 하나로 저장 (물리 없음, 겉모양만).

    out 이 URDF·메시보다 새로우면 다시 만들지 않는다. 반환: (min xyz, max xyz) base_link 기준."""
    import xml.etree.ElementTree as ET
    import numpy as np
    from pxr import Gf, Sdf, Usd, UsdGeom, Vt

    root = ET.parse(urdf).getroot()
    base = os.path.dirname(urdf)
    missing = [f for f in _visual_inputs(urdf)[1:] if not os.path.exists(f)]
    if missing:                         # 파일을 만들기 전에 먼저 확인 (빈 결과 파일이 남지 않게)
        raise SystemExit(f"메시 파일 {len(missing)}개가 없습니다 (예: {os.path.relpath(missing[0], base)})\n"
                         f"  {base} 에 meshes/ 폴더를 넣어 주세요 (amr_full.zip 압축 해제).")
    if not force and os.path.exists(out):
        newest = max(os.path.getmtime(f) for f in _visual_inputs(urdf) if os.path.exists(f))
        if os.path.getmtime(out) >= newest:
            bb = Sdf.Layer.FindOrOpen(out).customLayerData.get("amrVisualBBox")
            if bb is not None and len(bb) == 6:
                bb = [float(x) for x in bb]
                return tuple(bb[:3]), tuple(bb[3:])

    colors = {m.get("name"): m.find("color") for m in root.findall("material")}
    links = {l.get("name"): l for l in root.findall("link")}
    joints = root.findall("joint")
    child_of = {j.find("child").get("link"): j for j in joints}
    parents = {j.find("parent").get("link") for j in joints}
    root_link = next((n for n in links if n not in child_of), None) or next(iter(links))
    print(f"  겉모양: {os.path.basename(urdf)} (기준 링크 {root_link}) -> {os.path.basename(out)}")

    def link_tf(name):
        m = np.eye(4)
        while name in child_of:
            j = child_of[name]
            m = _origin_matrix(j.find("origin")) @ m
            name = j.find("parent").get("link")
        return m

    st = Usd.Stage.CreateNew(out) if not os.path.exists(out) else Usd.Stage.Open(out)
    st.GetRootLayer().Clear()
    UsdGeom.SetStageUpAxis(st, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(st, 1.0)
    top = UsdGeom.Xform.Define(st, VISUAL_ROOT)
    st.SetDefaultPrim(top.GetPrim())
    lo, hi = np.full(3, np.inf), np.full(3, -np.inf)
    n_tri = 0
    for lname, link in links.items():
        tf = link_tf(lname)
        for i, vis in enumerate(link.findall("visual")):
            mesh_el = vis.find("geometry/mesh")
            if mesh_el is None:
                continue                        # 상자·원통 visual 은 건너뜀 (이 URDF 는 메시뿐)
            fn = mesh_el.get("filename")
            if fn.startswith("package://"):
                fn = fn.split("://", 1)[1].split("/", 1)[1]
            path = os.path.join(base, fn)
            if not os.path.exists(path):
                raise SystemExit(f"메시 파일이 없습니다: {path}\n"
                                 "  URDF 옆에 meshes/ 폴더를 같이 넣어 주세요 (amr_full.zip 압축 해제).")
            tri = _read_stl(path)
            sc = mesh_el.get("scale")
            m = tf @ _origin_matrix(vis.find("origin"))
            v = tri.reshape(-1, 3).astype(np.float64)
            if sc:
                v = v * np.array([float(s) for s in sc.split()])
            v = v @ m[:3, :3].T + m[:3, 3]
            pts, idx = np.unique(v.astype(np.float32), axis=0, return_inverse=True)
            idx = idx.reshape(-1).astype(np.int32)
            lo, hi = np.minimum(lo, pts.min(0)), np.maximum(hi, pts.max(0))
            n_tri += len(tri)

            stem = os.path.splitext(os.path.basename(path))[0]
            name = stem if stem[0].isalpha() else f"m_{stem}"
            name = "".join(c if c.isalnum() or c == "_" else "_" for c in name)
            um = UsdGeom.Mesh.Define(st, f"{VISUAL_ROOT}/{lname}/{name}_{i}")
            um.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(pts))
            um.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(np.full(len(tri), 3, np.int32)))
            um.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(idx))
            um.CreateExtentAttr([Gf.Vec3f(*map(float, pts.min(0))), Gf.Vec3f(*map(float, pts.max(0)))])
            um.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
            um.CreateDoubleSidedAttr(True)
            mat = vis.find("material")
            col = None
            if mat is not None:
                col = mat.find("color")
                if col is None:
                    col = colors.get(mat.get("name"))
            if col is not None:
                r, g, b = (float(c) for c in col.get("rgba").split()[:3])
                um.CreateDisplayColorAttr([Gf.Vec3f(r, g, b)])
    if n_tri == 0:
        raise SystemExit(f"{urdf} 에 visual 메시가 없습니다")
    bb = [float(x) for x in (*lo, *hi)]
    st.GetRootLayer().customLayerData = {"amrVisualBBox": Vt.DoubleArray(bb), "source": os.path.basename(urdf)}
    st.GetRootLayer().Save()
    print(f"    삼각형 {n_tri:,}개, 크기 {hi[0]-lo[0]:.3f} x {hi[1]-lo[1]:.3f} x {hi[2]-lo[2]:.3f} m")
    return tuple(bb[:3]), tuple(bb[3:])


def _apply_visual(st, spec, spec_dir, r, force=False):
    """robot.json 의 visual: URDF 겉모양을 붙이고 상자 차체·바퀴·받침을 숨긴다 (물리는 유지)."""
    from pxr import Gf, UsdGeom
    v = spec.get("visual") or {}
    shapes = [ROBOT + "/Cube", ROBOT + "/front_sensor/sensor_mount", LIDAR2_MOUNT] + \
             [f"{ROBOT}/{n}_wheel" for n in WHEELS]
    holder = ROBOT + "/visual_model"
    if not v.get("urdf"):
        if st.GetPrimAtPath(holder).IsValid():          # 전에 겉모양을 붙였던 장면이면 상자로 되돌림
            st.RemovePrim(holder)
            for p in shapes[:1] + shapes[3:]:           # 받침은 RTX 에셋이 숨겼을 수 있어 그대로 둠
                if st.GetPrimAtPath(p).IsValid():
                    UsdGeom.Imageable(st.GetPrimAtPath(p)).MakeVisible()
        return ""
    urdf = os.path.normpath(os.path.join(spec_dir, v["urdf"]))
    if not os.path.exists(urdf):
        raise SystemExit(f"robot.json 의 visual.urdf 파일이 없습니다: {urdf}")
    out = os.path.join(spec_dir, spec["name"] + "_visual.usdc")
    lo, hi = build_visual_usd(urdf, out, force=force)

    # 정렬: 겉모양 바닥 = 지면(루트 원점은 바퀴 축 높이 r), 가로·세로 중심 = 로봇 중심. offset 으로 미세 조정
    yaw = math.radians(v.get("yaw", 0.0))
    cx, cy = (lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2
    rx, ry = cx * math.cos(yaw) - cy * math.sin(yaw), cx * math.sin(yaw) + cy * math.cos(yaw)
    ox, oy, oz = v.get("offset", [0.0, 0.0, 0.0])
    h = UsdGeom.Xform.Define(st, holder)
    h.GetPrim().GetReferences().ClearReferences()
    # 절대 경로: virtual_mapping 이 로봇 USD 를 output/ 으로 복사해 쓰므로 상대 경로는 깨진다
    h.GetPrim().GetReferences().AddReference(out.replace(os.sep, "/"))
    h.ClearXformOpOrder()
    h.AddTranslateOp().Set(Gf.Vec3d(-rx + ox, -ry + oy, -r - lo[2] + oz))
    h.AddOrientOp().Set(Gf.Quatf(math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)))
    if v.get("hide_box", True):
        for p in shapes:
            if st.GetPrimAtPath(p).IsValid():
                UsdGeom.Imageable(st.GetPrimAtPath(p)).MakeInvisible()
    return (f", 겉모양 {os.path.basename(urdf)} "
            f"({hi[0]-lo[0]:.2f} x {hi[1]-lo[1]:.2f} x {hi[2]-lo[2]:.2f} m)")


def load_spec(path=DEFAULT_SPEC):
    return json.load(open(path, encoding="utf-8"))


def save_spec(spec, path=DEFAULT_SPEC):
    with open(path, "w", encoding="utf-8") as f:
        json.dump(spec, f, ensure_ascii=False, indent=2)
        f.write("\n")


def derived(spec):
    """사양에서 계산되는 값 (좌우 바퀴 간격, 경로 계산 반경)."""
    b, w = spec["body"], spec["wheels"]
    track = 2 * (b["width"] / 2 - w["side_inset"] - w["width"] / 2)
    radius = math.hypot(b["length"] / 2, b["width"] / 2) + spec.get("planning_margin", 0.05)
    return {"wheel_track": track, "robot_radius": radius}


def apply_spec(st, spec, spec_dir=None, force_visual=False):
    """열려 있는 stage 의 로봇(/World/simplerobot)을 사양대로 바꾼다 (저장은 안 함).

    AMR Tools 확장이 열린 장면에 바로 적용할 때도 이 함수를 쓴다.
    spec_dir: robot.json 폴더 (visual.urdf 상대 경로 기준). 없으면 로봇 prim 에 적힌 spec 경로로 찾는다."""
    from pxr import Gf, Sdf, UsdGeom
    b, w, l, d = spec["body"], spec["wheels"], spec["lidar"], spec["drive"]
    L, W, H, clr = b["length"], b["width"], b["height"], b["ground_clearance"]
    r, ww = w["radius"], w["width"]
    xw = w["front_rear_distance"] / 2
    yw = W / 2 - w["side_inset"] - ww / 2
    hc = H - clr                       # 차체 상자 높이
    zc = clr + hc / 2 - r              # 차체 중심 (루트 = 바퀴 축 높이 기준)
    if r * 2 > H + 0.05:
        print(f"  ! 바퀴 지름 {2 * r:.2f} m 가 차체 높이 {H:.2f} m 보다 큼")

    root = st.GetPrimAtPath(ROBOT)
    t = root.GetAttribute("xformOp:translate").Get() or Gf.Vec3d(0, 0, 0)
    _set_op(root, "translate", Gf.Vec3d(t[0], t[1], r))     # 장면에 놓인 x, y 는 유지
    chassis = st.GetPrimAtPath(ROBOT + "/Cube")
    _set_op(chassis, "translate", Gf.Vec3d(0, 0, zc))
    _set_op(chassis, "scale", Gf.Vec3f(L, W, hc))

    def in_chassis(x, y, z):           # 차체 로컬(스케일 전) 좌표 - 관절 기준점용
        return Gf.Vec3f(x / L, y / W, (z - zc) / hc)

    for name, (sx, sy) in WHEELS.items():
        wheel = st.GetPrimAtPath(f"{ROBOT}/{name}_wheel")
        _set_op(wheel, "translate", Gf.Vec3d(sx * xw, sy * yw, 0))
        _set_op(wheel, "scale", Gf.Vec3f(2 * r, 2 * r, ww))
        joint = st.GetPrimAtPath(f"{ROBOT}/{name}_wheel/{name}_joint")
        joint.GetAttribute("physics:localPos0").Set(in_chassis(sx * xw, sy * yw, 0))
        joint.GetAttribute("physics:localPos1").Set(Gf.Vec3f(0, 0, 0))

    # 센서: front_sensor 원점 = 루트 원점, 받침대는 LiDAR 바로 아래
    lz = l["z"] - r                    # 루트 기준 LiDAR 높이
    sensor = st.GetPrimAtPath(ROBOT + "/front_sensor")
    _set_op(sensor, "translate", Gf.Vec3d(0, 0, 0))
    mount = st.GetPrimAtPath(ROBOT + "/front_sensor/sensor_mount")
    ms = Gf.Vec3f(0.08, 0.08, 0.05)
    mc = Gf.Vec3d(l["x"] - 0.02, l["y"], lz - 0.045)
    _set_op(mount, "translate", mc)
    _set_op(mount, "scale", ms)
    fj = st.GetPrimAtPath(ROBOT + "/front_sensor/FixedJoint")
    fj.GetAttribute("physics:localPos0").Set(in_chassis(0, 0, 0))
    fj.GetAttribute("physics:localPos1").Set(Gf.Vec3f(-mc[0] / ms[0], -mc[1] / ms[1], -mc[2] / ms[2]))

    lidar = st.GetPrimAtPath(LIDAR)
    _place_lidar(lidar, l, l["x"], l["y"], l.get("yaw", 0.0), lz)

    # 두 번째 LiDAR: 앞 LiDAR 의 속성을 그대로 복사한 prim (같은 받침 강체에 붙음)
    l2 = spec.get("lidar2") or {}
    lidar_paths = [LIDAR]
    rear = st.GetPrimAtPath(LIDAR2)
    if float(l2.get("enabled", 0)) > 0.5:
        if not rear.IsValid():
            rear = st.DefinePrim(LIDAR2, lidar.GetTypeName())
            for a in lidar.GetAttributes():
                if a.HasAuthoredValue():
                    rear.CreateAttribute(a.GetName(), a.GetTypeName(), a.IsCustom()).Set(a.Get())
        rear.SetActive(True)
        _place_lidar(rear, l, l2["x"], l2["y"], l2.get("yaw", 180.0), lz)
        cube = UsdGeom.Cube.Define(st, LIDAR2_MOUNT)       # 받침 모양만 (충돌 없음)
        cube.GetSizeAttr().Set(1.0)
        cube.GetDisplayColorAttr().Set([Gf.Vec3f(0.25, 0.25, 0.25)])
        xf = UsdGeom.Xformable(cube.GetPrim())
        if not cube.GetPrim().GetAttribute("xformOp:translate").IsValid():
            xf.AddTranslateOp(); xf.AddScaleOp()
        back = 0.02 if l2["x"] < 0 else -0.02
        _set_op(cube.GetPrim(), "translate", Gf.Vec3d(l2["x"] + back, l2["y"], lz - 0.045))
        _set_op(cube.GetPrim(), "scale", Gf.Vec3f(ms))
        cube.GetPrim().SetActive(True)
        lidar_paths.append(LIDAR2)
    else:
        for path in (LIDAR2, LIDAR2_MOUNT):
            if st.GetPrimAtPath(path).IsValid():
                st.GetPrimAtPath(path).SetActive(False)
    root.CreateAttribute("amr:lidarPaths", Sdf.ValueTypeNames.StringArray).Set(lidar_paths)

    # RTX LiDAR (선택, robot.json 의 rtx_lidar): 각 PhysX LiDAR 의 자식으로 같은 자세의 RTX 센서를 둔다.
    # 스캔 스크립트는 amr:rtxLidarPaths 가 있으면 PhysX 대신 RTX 점을 기록한다 (재질 반사 반영).
    # PhysX LiDAR 는 주행 스크립트의 장애물 정지용으로 그대로 남는다.
    rtx = spec.get("rtx_lidar") or {}
    rtx_paths = []
    if rtx.get("asset") and "://" not in rtx["asset"] and not os.path.exists(rtx["asset"]):
        raise SystemExit("robot.json 의 rtx_lidar.asset 에 microScan3 에셋 URL(또는 파일 경로)을 넣어 주세요")
    if rtx.get("asset"):
        # 센서 에셋(예: SICK microScan3)을 통째로 각 PhysX LiDAR 자식으로 붙인다: 외관 + RTX LiDAR.
        # 에셋 루트에 들어 있는 자세 값은 항등으로 덮어써서 PhysX LiDAR 와 위치·방향을 맞춘다.
        for p in lidar_paths:
            old = st.GetPrimAtPath(p + "/rtx")
            if old.IsValid():
                st.RemovePrim(old.GetPath())
            rtx_paths.append(_attach_sensor_asset(st, p + "/sensor_model", rtx["asset"],
                                                  rtx.get("asset_lidar")))
        for mpath in (ROBOT + "/front_sensor/sensor_mount", LIDAR2_MOUNT):   # 받침 상자는 안 보이게 (물리는 유지)
            mp = st.GetPrimAtPath(mpath)
            if mp.IsValid():
                UsdGeom.Imageable(mp).MakeInvisible()
    elif rtx.get("config"):
        for p in lidar_paths:
            cam = UsdGeom.Camera.Define(st, p + "/rtx")
            cp = cam.GetPrim()
            cp.CreateAttribute("cameraSensorType", Sdf.ValueTypeNames.Token).Set("lidar")
            cp.CreateAttribute("sensorModelPluginName", Sdf.ValueTypeNames.String).Set(
                rtx.get("plugin", "omni.sensors.nv.lidar.lidar_core.plugin"))
            cp.CreateAttribute("sensorModelConfig", Sdf.ValueTypeNames.String).Set(rtx["config"])
            cam.GetClippingRangeAttr().Set(Gf.Vec2f(1.0, 1000000.0))
            rtx_paths.append(p + "/rtx")
    if rtx_paths:
        root.CreateAttribute("amr:rtxLidarPaths", Sdf.ValueTypeNames.StringArray).Set(rtx_paths)
    elif root.GetAttribute("amr:rtxLidarPaths").IsValid():
        root.RemoveProperty("amr:rtxLidarPaths")

    # 3D LiDAR (선택, robot.json 의 rtx_lidar3d): 차체 위 지정 위치에 센서 에셋을 붙인다.
    # 2D 맵 기록(PhysX 앞뒤 스캐너)은 그대로 두고, 스캔 스크립트가 3D 점을 따로 *_3d.npz 에 기록한다.
    l3 = spec.get("rtx_lidar3d") or {}
    p3 = []
    if l3.get("asset") and "://" not in l3["asset"] and not os.path.exists(l3["asset"]):
        raise SystemExit("robot.json 의 rtx_lidar3d.asset 에 3D LiDAR 에셋 URL(또는 파일 경로)을 넣어 주세요")
    if l3.get("asset"):
        hp = ROBOT + "/front_sensor/lidar3d"
        h = UsdGeom.Xform.Define(st, hp)
        h.ClearXformOpOrder()
        h.AddTranslateOp().Set(Gf.Vec3d(l3.get("x", 0.0), l3.get("y", 0.0), l3.get("z", 0.6) - r))
        yaw3 = math.radians(l3.get("yaw", 0.0))
        h.AddOrientOp().Set(Gf.Quatf(math.cos(yaw3 / 2), 0, 0, math.sin(yaw3 / 2)))
        p3.append(_attach_sensor_asset(st, hp + "/sensor_model", l3["asset"], l3.get("asset_lidar")))
    elif l3.get("config"):                             # 에셋 없이 설정 이름으로 센서만 (외관 없음)
        hp = ROBOT + "/front_sensor/lidar3d"
        h = UsdGeom.Xform.Define(st, hp)
        h.ClearXformOpOrder()
        h.AddTranslateOp().Set(Gf.Vec3d(l3.get("x", 0.0), l3.get("y", 0.0), l3.get("z", 0.6) - r))
        yaw3 = math.radians(l3.get("yaw", 0.0))
        h.AddOrientOp().Set(Gf.Quatf(math.cos(yaw3 / 2), 0, 0, math.sin(yaw3 / 2)))
        cam = UsdGeom.Camera.Define(st, hp + "/rtx")
        cp = cam.GetPrim()
        cp.CreateAttribute("cameraSensorType", Sdf.ValueTypeNames.Token).Set("lidar")
        cp.CreateAttribute("sensorModelPluginName", Sdf.ValueTypeNames.String).Set(
            l3.get("plugin", "omni.sensors.nv.lidar.lidar_core.plugin"))
        cp.CreateAttribute("sensorModelConfig", Sdf.ValueTypeNames.String).Set(l3["config"])
        cam.GetClippingRangeAttr().Set(Gf.Vec2f(1.0, 1000000.0))
        p3.append(hp + "/rtx")
    if p3:
        root.CreateAttribute("amr:rtx3dPaths", Sdf.ValueTypeNames.StringArray).Set(p3)
    if not p3 and root.GetAttribute("amr:rtx3dPaths").IsValid():
        root.RemoveProperty("amr:rtx3dPaths")

    if spec_dir is None:
        sp = root.GetCustomDataByKey("spec")
        spec_dir = os.path.dirname(os.path.join(ROOT, sp)) if sp else HERE
    vis_note = _apply_visual(st, spec, spec_dir, r, force=force_visual)

    radius = math.hypot(L / 2, W / 2) + spec.get("planning_margin", 0.05)
    meta = {"amr:length": L, "amr:width": W, "amr:height": H, "amr:lidarHeight": l["z"],
            "amr:lidarX": l["x"], "amr:lidarY": l["y"], "amr:robotRadius": radius,
            "amr:param:amr_wheel_radius": r, "amr:param:amr_wheel_base": 2 * yw,
            "amr:param:amr_max_speed": d["max_speed"], "amr:param:amr_accel": d["accel"],
            "amr:param:amr_max_turn_rate": d["max_turn_rate"],
            "amr:param:amr_obstacle_dist": d["obstacle_dist"]}
    for k, v in meta.items():
        root.CreateAttribute(k, Sdf.ValueTypeNames.Double).Set(float(v))
    second = (f" + LiDAR 2 ({l2['x']}, {l2['y']}, 방향 {l2.get('yaw', 180.0):g}°)"
              if len(lidar_paths) > 1 else "")
    return (f"차체 {L} x {W} x {H} m, 바퀴 r={r} m (좌우 간격 {2 * yw:.2f} m), "
            f"LiDAR ({l['x']}, {l['y']}, 높이 {l['z']}){second} {l['horizontal_fov']:g}°/{l['horizontal_resolution']:g}°, "
            f"{l['min_range']}~{l['max_range']} m, 경로 계산 반경 {radius:.2f} m"
            + (f", RTX LiDAR {rtx.get('asset') or rtx.get('config')} x{len(rtx_paths)}" if rtx_paths else "")
            + (f", 3D LiDAR {l3.get('config') or ''} 높이 {l3.get('z', 0.6)} m ({p3[0]})" if p3 else "")
            + vis_note)


def build(spec_path=DEFAULT_SPEC, force_visual=False):
    """템플릿을 복사해 사양을 적용한 로봇 USD 를 만든다 -> 만든 파일 경로."""
    from pxr import Usd
    spec = load_spec(spec_path)
    sdir = os.path.dirname(os.path.abspath(spec_path))
    template = os.path.normpath(os.path.join(sdir, spec.get("template", "../mobile.usd")))
    out = os.path.join(sdir, spec["name"] + ".usd")
    try:
        shutil.copyfile(template, out)
    except PermissionError:
        raise SystemExit(f"{os.path.relpath(out, ROOT)} 를 덮어쓸 수 없습니다 - 다른 프로그램(Isaac Sim 등)이 "
                         "이 파일을 열고 있습니다. Isaac Sim 을 닫고 python.bat robots/build_robot.py 로 다시 만드세요.")
    st = Usd.Stage.Open(out)
    summary = apply_spec(st, spec, spec_dir=sdir, force_visual=force_visual)
    st.GetPrimAtPath(ROBOT).SetCustomDataByKey("spec", os.path.relpath(spec_path, ROOT).replace(os.sep, "/"))
    st.GetRootLayer().Save()
    print(f"{os.path.relpath(out, ROOT)}: {summary}")
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("spec", nargs="?", default=DEFAULT_SPEC)
    ap.add_argument("--rebuild-visual", action="store_true",
                    help="겉모양 USD(<name>_visual.usdc)를 메시가 안 바뀌었어도 다시 만듦")
    args = ap.parse_args()
    mb._init_usd(headless=True)
    build(os.path.abspath(args.spec), force_visual=args.rebuild_visual)


if __name__ == "__main__":
    main()
