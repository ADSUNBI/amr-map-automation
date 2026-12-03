"""현장 3D 모델(USD) -> 맵핑 경로 -> 로봇 합치기 -> Isaac Sim 가상 주행·스캔.

입력은 현장 모델 USD 하나다 (예: sites/tr/tr.usda). 경로는 모델을 직접 잘라서
계산하므로, Isaac Sim 에서 모델을 고치면 다음 실행 때 경로도 그에 맞춰진다.

1. 단면: 모델의 충돌체(collider)를 높이별로 자른다.
   - 로봇 몸체 높이 여러 곳 -> 로봇이 지나갈 수 없는 곳 (장애물)
   - LiDAR 높이 -> LiDAR 가 보는 면 (관측 대상)
   작은 물체(고깔 등, 단면 둘레 < --small-perimeter)와 반사판(ant:reflector)은
   장애물로만 쓰고 면 관측 대상에서는 뺀다. ant:keepOut 표시된 닫힌 선(설비 자리)도
   장애물로 넣어, 설비를 아직 모델링하지 않았어도 그 자리를 피한다.
2. 경로: 관측 대상 면을 다 보는 단순한 한 바퀴 경로 (map_builder.coverage_scan_route).
3. 결과 (output/<현장>/route/, 기준맵만 output/<현장>/)
   <현장>_route.usda  맵핑 경로 노드만 담은 레이어 (모델 파일은 건드리지 않음)
   <현장>_env.usda    경로 레이어 + 현장 모델
   <현장>_scene.usd   로봇 + 환경. Isaac Sim 이 이 파일로 열림
   <현장>_route.json, <현장>_route.png   확인용
   주행 중 scan_log.npz, amr_route.ply 가 같은 폴더에 저장됨
   Isaac Sim 창을 닫으면 core/map2_converter.py 로 기준맵 output/<현장>/<현장>_standard.map2 를 바로 만든다
   (--no-convert 로 끔. 배포용 맵은 transform_map2.py 로 따로 만든다)

사용 (Isaac Sim 폴더에서)
  python.bat virtual_driving.py                                  # sites/tr/tr.usda
  python.bat virtual_driving.py --model sites/xx/xx.usda       # 다른 현장
  python.bat virtual_driving.py --no-launch                      # 파일만 만들기
  python.bat virtual_driving.py --scan-height 0.75               # LiDAR 만 0.75 m 로 올려 주행
                                   (경로는 그대로, 로그는 scan_log_h075.npz)
"""
import argparse
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "core"))   # 공용 코드: core/map_builder.py
import map_builder as mb  # noqa: E402

CONFIG = {
    "model": "sites/tr/tr.usda",
    "out_dir": None,              # None: output/<모델 이름>
    "robot": "robots/tr_amr/tr_amr.usd",   # robots/build_robot.py 로 만든 로봇
    # 아래 셋은 로봇 USD 에 적힌 치수(amr:lidarHeight, amr:height, amr:robotRadius)를
    # 쓰고, 로봇 파일에 없을 때만 이 값을 쓴다
    "lidar_height": 0.20,         # m
    "robot_height": 0.27,         # m
    "robot_radius": 0.8,          # m
    "view_range": 8.0,
    "view_incidence": 60.0,
    "small_perimeter": 1.2,       # m, 이보다 작은 단면은 면 관측 대상에서 제외
}


# ---------------------------------------------------------------- 모델 -> 삼각형

def _ring(r, z, n):
    return [(r * math.cos(2 * math.pi * k / n), r * math.sin(2 * math.pi * k / n), z) for k in range(n)]


def _axis(p, axis):
    u, v, w = p
    return {"X": (w, u, v), "Y": (u, w, v)}.get(axis, (u, v, w))


def _local_triangles(prim):
    """기본 도형과 메시를 로컬 좌표 삼각형 목록으로."""
    UsdGeom = mb.UsdGeom
    tris = []
    if prim.IsA(UsdGeom.Cube):
        s = (UsdGeom.Cube(prim).GetSizeAttr().Get() or 2.0) / 2
        v = [(x * s, y * s, z * s) for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)]
        for q in ((0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)):
            tris += [(v[q[0]], v[q[1]], v[q[2]]), (v[q[0]], v[q[2]], v[q[3]])]
        return tris
    n = 24
    if prim.IsA(UsdGeom.Cylinder) or prim.IsA(UsdGeom.Capsule) or prim.IsA(UsdGeom.Cone):
        g = UsdGeom.Gprim(prim)
        r = prim.GetAttribute("radius").Get() or 1.0
        h = prim.GetAttribute("height").Get() or 2.0
        axis = prim.GetAttribute("axis").Get() or "Z"
        if prim.IsA(UsdGeom.Capsule):
            h += 2 * r
        lo = _ring(r, -h / 2, n)
        hi = [(0.0, 0.0, h / 2)] * n if prim.IsA(UsdGeom.Cone) else _ring(r, h / 2, n)
        for k in range(n):
            a, b = k, (k + 1) % n
            tris += [(lo[a], lo[b], hi[b]), (lo[a], hi[b], hi[a])]
            tris += [((0.0, 0.0, -h / 2), lo[b], lo[a]), ((0.0, 0.0, h / 2), hi[a], hi[b])]
        return [tuple(_axis(p, axis) for p in t) for t in tris]
    if prim.IsA(UsdGeom.Sphere):
        r = UsdGeom.Sphere(prim).GetRadiusAttr().Get() or 1.0
        rows = [_ring(r * math.sin(math.pi * i / 10), -r * math.cos(math.pi * i / 10), 16) for i in range(11)]
        for i in range(10):
            for k in range(16):
                a, b = k, (k + 1) % 16
                tris += [(rows[i][a], rows[i][b], rows[i + 1][b]), (rows[i][a], rows[i + 1][b], rows[i + 1][a])]
        return tris
    if prim.IsA(UsdGeom.Mesh):
        m = UsdGeom.Mesh(prim)
        pts, cnt, idx = m.GetPointsAttr().Get(), m.GetFaceVertexCountsAttr().Get(), m.GetFaceVertexIndicesAttr().Get()
        if not pts or not cnt or not idx:
            return []
        k = 0
        for c in cnt:
            f = idx[k:k + c]
            k += c
            tris += [(tuple(pts[f[0]]), tuple(pts[f[j]]), tuple(pts[f[j + 1]])) for j in range(1, c - 1)]
        return tris
    return []


def _flag(prim, name):
    while prim and prim.IsValid() and str(prim.GetPath()) != "/":
        a = prim.GetAttribute(name)
        if a and a.IsValid() and a.Get():
            return True
        prim = prim.GetParent()
    return False


def _has_collider(prim):
    UsdPhysics = mb.UsdPhysics
    while prim and prim.IsValid() and str(prim.GetPath()) != "/":
        if prim.HasAPI(UsdPhysics.CollisionAPI):
            return True
        prim = prim.GetParent()
    return False


def collect_geometry(stage):
    """모델의 도형 -> [{path, tris(n,3,3) 월드, collider, reflector}], keep-out 선분."""
    import numpy as np
    Usd, UsdGeom = mb.Usd, mb.UsdGeom
    items, keepout = [], []
    cache = UsdGeom.XformCache(Usd.TimeCode.Default())
    for prim in Usd.PrimRange.Stage(stage, Usd.TraverseInstanceProxies()):
        path = str(prim.GetPath())
        if "/Waypoints" in path or "/Lights" in path:
            continue
        if prim.IsA(UsdGeom.BasisCurves) and _flag(prim, "ant:keepOut"):
            M = np.array(cache.GetLocalToWorldTransform(prim))
            P = np.array(UsdGeom.BasisCurves(prim).GetPointsAttr().Get(), dtype=float)
            P = (np.c_[P, np.ones(len(P))] @ M)[:, :2]
            keepout += [[*P[i], *P[i + 1]] for i in range(len(P) - 1)]
            continue
        if not prim.IsA(UsdGeom.Gprim):
            continue
        img = UsdGeom.Imageable(prim)
        if img.ComputePurpose() == UsdGeom.Tokens.guide or img.ComputeVisibility() == UsdGeom.Tokens.invisible:
            continue
        loc = _local_triangles(prim)
        if not loc:
            continue
        M = np.array(cache.GetLocalToWorldTransform(prim))
        T = np.array(loc, dtype=float).reshape(-1, 3)
        T = (np.c_[T, np.ones(len(T))] @ M)[:, :3].reshape(-1, 3, 3)
        items.append({"path": path, "tris": T, "collider": _has_collider(prim),
                      "reflector": _flag(prim, "ant:reflector")})
    return items, keepout


def _inside(pt, segs):
    """점이 선분들로 둘러싸인 단면 안쪽인지 (반직선 교차 횟수)."""
    x, y = pt
    c = 0
    for x1, y1, x2, y2 in segs:
        if (y1 > y) != (y2 > y) and x < x1 + (y - y1) * (x2 - x1) / (y2 - y1):
            c += 1
    return c % 2 == 1


def oriented_faces(cut):
    """단면 선분마다 물체 바깥쪽 법선을 붙임 -> [x1, y1, x2, y2, nx, ny]."""
    out = []
    segs = cut.tolist()
    for x1, y1, x2, y2 in segs:
        L = math.hypot(x2 - x1, y2 - y1)
        if L < 1e-6:
            continue
        nx, ny = -(y2 - y1) / L, (x2 - x1) / L
        if _inside(((x1 + x2) / 2 + nx * 0.005, (y1 + y2) / 2 + ny * 0.005), segs):
            nx, ny = -nx, -ny
        out.append([x1, y1, x2, y2, nx, ny])
    return out


def slice_triangles(T, z):
    """삼각형들을 높이 z 평면으로 자른 선분 (n,4)."""
    import numpy as np
    if len(T) == 0:
        return np.zeros((0, 4))
    d = T[:, :, 2] - z
    d = np.where(np.abs(d) < 1e-9, 1e-9, d)
    s = d > 0
    hit = s.any(1) & ~s.all(1)
    T, d = T[hit], d[hit]
    if not len(T):
        return np.zeros((0, 4))
    E, P = [], []
    for a, b in ((0, 1), (1, 2), (2, 0)):
        E.append((d[:, a] > 0) != (d[:, b] > 0))
        with np.errstate(divide="ignore", invalid="ignore"):
            t = d[:, a] / (d[:, a] - d[:, b])
            P.append(T[:, a, :2] + (T[:, b, :2] - T[:, a, :2]) * t[:, None])
    E, P = np.stack(E, 1), np.stack(P, 1)
    order = np.argsort(~E, axis=1, kind="stable")[:, :2]
    rows = np.arange(len(T))
    return np.c_[P[rows, order[:, 0]], P[rows, order[:, 1]]]


# ---------------------------------------------------------------- 경로 레이어

def write_route_layer(path, model_stage, waypoints, home):
    Usd, UsdGeom, Sdf, Gf = mb.Usd, mb.UsdGeom, mb.Sdf, mb.Gf
    if os.path.exists(path):
        stage = Usd.Stage.Open(path)
        stage.GetRootLayer().Clear()
    else:
        stage = Usd.Stage.CreateNew(path)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    stage.OverridePrim("/Environment")
    scope = UsdGeom.Scope.Define(stage, "/Environment/Waypoints")
    if home is not None:
        scope.GetPrim().CreateAttribute("ant:homeNode", Sdf.ValueTypeNames.Int).Set(int(home))
    old = model_stage.GetPrimAtPath("/Environment/Waypoints")
    if old and old.IsValid():                       # 모델에 남은 예전 노드는 끔
        for c in old.GetChildren():
            stage.OverridePrim(c.GetPath()).SetActive(False)
    for nid, name, x, y, deg, links in waypoints:
        p = f"/Environment/Waypoints/Node_{nid:02d}"
        x_ = UsdGeom.Xform.Define(stage, p)
        xf = UsdGeom.Xformable(x_)
        xf.AddTranslateOp().Set(Gf.Vec3d(x, y, 0.0))
        xf.AddRotateZOp().Set(float(deg))
        prim = x_.GetPrim()
        prim.CreateAttribute("ant:nodeId", Sdf.ValueTypeNames.Int).Set(int(nid))
        prim.CreateAttribute("ant:name", Sdf.ValueTypeNames.String).Set(str(name))
        prim.CreateAttribute("ant:linksTo", Sdf.ValueTypeNames.IntArray).Set([int(v) for v in links])
        mk = UsdGeom.Cylinder.Define(stage, p + "/Marker")
        mk.GetRadiusAttr().Set(0.12)
        mk.GetHeightAttr().Set(0.05)
        mk.GetAxisAttr().Set("Z")
        UsdGeom.Xformable(mk).AddTranslateOp().Set(Gf.Vec3d(0, 0, 0.03))
        UsdGeom.Imageable(mk).CreatePurposeAttr().Set(UsdGeom.Tokens.guide)
        tip = UsdGeom.Cone.Define(stage, p + "/Heading")
        tip.GetRadiusAttr().Set(0.09)
        tip.GetHeightAttr().Set(0.3)
        tip.GetAxisAttr().Set("X")
        UsdGeom.Xformable(tip).AddTranslateOp().Set(Gf.Vec3d(0.35, 0, 0.03))
        UsdGeom.Imageable(tip).CreatePurposeAttr().Set(UsdGeom.Tokens.guide)
    stage.GetRootLayer().Save()


def write_env_layer(path, route, model):
    Usd, UsdGeom = mb.Usd, mb.UsdGeom
    stage = Usd.Stage.CreateNew(path) if not os.path.exists(path) else Usd.Stage.Open(path)
    layer = stage.GetRootLayer()
    layer.Clear()
    rel = os.path.relpath(model, os.path.dirname(path)).replace(os.sep, "/")
    layer.subLayerPaths.append("./" + os.path.basename(route))     # 앞쪽이 우선
    layer.subLayerPaths.append(rel if rel.startswith(".") else "./" + rel)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    layer.defaultPrim = "Environment"
    layer.Save()


def save_preview(path, obstacles, faces, keepout, wps, start, rep):
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        return
    fig, ax = plt.subplots(figsize=(9, 11))
    for s in obstacles:
        ax.plot([s[0], s[2]], [s[1], s[3]], "-", color="#bbbbbb", lw=1)
    for s in keepout:
        ax.plot([s[0], s[2]], [s[1], s[3]], "--", color="#1f77b4", lw=1)
    for s in faces:
        ax.plot([s[0], s[2]], [s[1], s[3]], "-", color="#333333", lw=1.4)
    W = {w[0]: w for w in wps}
    for w in wps:
        for l in w[5]:
            if l > w[0]:
                ax.plot([w[2], W[l][2]], [w[3], W[l][3]], "-", color="#2ca02c", lw=1.6)
        ax.plot(w[2], w[3], "o", color="#2ca02c", ms=5)
        ax.annotate(str(w[0]), (w[2], w[3]), xytext=(4, 4), textcoords="offset points", fontsize=7)
    ax.plot(W[start][2], W[start][3], "s", mfc="none", mec="r", ms=12, mew=2)
    ax.set_title(f"route: {rep['nodes']} nodes, {rep['loop_length_m']:.0f} m, "
                 f"faces seen {rep['covered_frac'] * 100:.1f}% (max {rep['reachable_frac'] * 100:.1f}%)")
    ax.set_aspect("equal")
    ax.grid(alpha=.2)
    fig.tight_layout()
    fig.savefig(path, dpi=90)


def set_scan_height(scene, h):
    """장면 파일(로봇 복사본) 안의 LiDAR 들을 바닥에서 h m 높이로 옮김. 로봇 원본 파일은 그대로."""
    Usd, Gf = mb.Usd, mb.Gf
    st = Usd.Stage.Open(scene)
    robot = st.GetPrimAtPath(mb.CONFIG["robot_path"])
    a = robot.GetAttribute("amr:lidarPaths") if robot and robot.IsValid() else None
    paths = list(a.Get()) if a and a.IsValid() and a.Get() else [mb.CONFIG["robot_path"] + "/front_sensor/Lidar"]
    moved = []
    for p in paths:
        prim = st.GetPrimAtPath(p)
        if not prim or not prim.IsValid() or not prim.IsActive():
            continue
        # LiDAR 스키마를 모르는 환경에서도 되게 xformOp:translate 속성을 직접 다룸 (translate 가 맨 바깥 변환)
        ta = prim.GetAttribute("xformOp:translate")
        if not ta or not ta.IsValid() or ta.Get() is None:
            continue
        t = ta.Get()
        parent = mb.UsdGeom.Xformable(prim.GetParent()).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
        w = parent.Transform(Gf.Vec3d(t[0], t[1], t[2]))
        nt = parent.GetInverse().Transform(Gf.Vec3d(w[0], w[1], h))
        ta.Set(type(t)(nt[0], nt[1], nt[2]))
        moved.append(f"{prim.GetName()} {w[2]:.2f}->{h:.2f}")
    robot.CreateAttribute("amr:lidarHeight", mb.Sdf.ValueTypeNames.Double).Set(float(h))
    st.GetRootLayer().Save()
    del robot, st
    return moved


# ---------------------------------------------------------------- main

def main():
    import numpy as np
    C = CONFIG
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--model", default=C["model"], help="현장 모델 USD")
    ap.add_argument("--out-dir", default=C["out_dir"])
    ap.add_argument("--robot", default=C["robot"], help="로봇 씬 USD ('' 이면 장면 합치기 생략)")
    ap.add_argument("--lidar-height", type=float, default=None, help="기본: 로봇 USD 의 amr:lidarHeight")
    ap.add_argument("--robot-height", type=float, default=None, help="기본: 로봇 USD 의 amr:height")
    ap.add_argument("--robot-radius", type=float, default=None, help="기본: 로봇 USD 의 amr:robotRadius")
    ap.add_argument("--view-range", type=float, default=C["view_range"])
    ap.add_argument("--view-incidence", type=float, default=C["view_incidence"])
    ap.add_argument("--small-perimeter", type=float, default=C["small_perimeter"])
    ap.add_argument("--seed", type=float, nargs=2, default=None, metavar=("X", "Y"),
                    help="자유공간 시작점 (경계가 열려 있어 바깥으로 새면 홀 안쪽 한 점을 지정)")
    ap.add_argument("--log-name", default=None, help="스캔 로그 파일 이름 (기본 scan_log.npz / scan_log_hXXX.npz)")
    ap.add_argument("--scan-height", type=float, default=None,
                    help="주행 때 LiDAR 를 이 높이(m)로 옮김. 로봇 파일은 그대로, 경로도 로봇 파일 높이로 계산해 "
                         "높이끼리 같은 경로. 로그는 scan_log_h<cm>.npz")
    ap.add_argument("--no-launch", action="store_true")
    ap.add_argument("--no-convert", action="store_true",
                    help="Isaac Sim 을 닫은 뒤 기준맵(map2) 자동 변환을 하지 않음")
    ap.add_argument("--no-ext", action="store_true")
    args = ap.parse_args()

    model = mb._resolve(args.model)
    if not os.path.exists(model):
        raise SystemExit(f"현장 모델이 없습니다: {model}")
    site = os.path.splitext(os.path.basename(model))[0]
    site_dir = mb._resolve(args.out_dir or os.path.join("output", site))   # 기준맵 <현장>_standard.map2
    out_dir = os.path.join(site_dir, "route")                              # 그 밖의 생성물 전부
    os.makedirs(out_dir, exist_ok=True)

    mb._init_usd(headless=args.no_launch)

    # 로봇 치수: 로봇 USD 에 적힌 값 > 명령행 > CONFIG
    spec = {}
    if args.robot and os.path.exists(mb._resolve(args.robot)):
        rstage = mb.Usd.Stage.Open(mb._resolve(args.robot))      # 참조를 잡아 둬야 prim 이 유효
        rp = rstage.GetPrimAtPath(mb.CONFIG["robot_path"])
        for key, attr in (("lidar_height", "amr:lidarHeight"), ("robot_height", "amr:height"),
                          ("robot_radius", "amr:robotRadius")):
            a = rp.GetAttribute(attr) if rp and rp.IsValid() else None
            if a and a.IsValid() and a.Get() is not None:
                spec[key] = float(a.Get())
        # 값만 읽고 바로 닫는다. 열어 둔 채로 Isaac Sim 을 띄우면 Windows 에서 로봇 USD 파일이
        # 잠겨, AMR Tools 의 Rebuild robot USD 가 파일을 덮어쓰지 못한다
        del rp, rstage
    for key in ("lidar_height", "robot_height", "robot_radius"):
        if getattr(args, key) is None:
            setattr(args, key, spec.get(key, C[key]))
    print(f"  로봇: {os.path.relpath(mb._resolve(args.robot), HERE) if args.robot else '-'} - LiDAR 높이 "
          f"{args.lidar_height:g} m, 몸체 높이 {args.robot_height:g} m, 경로 계산 반경 {args.robot_radius:g} m"
          + ("" if spec else " (로봇 파일에 치수 없음 - 기본값)"))
    stage = mb.Usd.Stage.Open(model)
    items, keepout = collect_geometry(stage)

    # 1. 단면
    levels = [0.03] + [z for z in (0.10, args.lidar_height, args.robot_height - 0.01) if z > 0.03]
    obstacles, faces = [], []
    no_coll, small, refl = [], 0, 0
    for it in items:
        cut = slice_triangles(it["tris"], args.lidar_height)
        body = [slice_triangles(it["tris"], z) for z in levels]
        if not it["collider"]:
            if len(cut) or any(len(b) for b in body):
                no_coll.append(it["path"])
            continue
        for b in body:
            obstacles += b.tolist()
        if not len(cut):
            continue
        per = float(np.hypot(cut[:, 2] - cut[:, 0], cut[:, 3] - cut[:, 1]).sum())
        if it["reflector"]:
            refl += 1
        elif per < args.small_perimeter:
            small += 1
        else:
            faces += oriented_faces(cut)
    obstacles += keepout
    print(f"[1/3] {os.path.relpath(model, HERE)}: 도형 {len(items)}, LiDAR {args.lidar_height:g} m 단면 "
          f"면 {len(faces)}, 작은 물체 {small}, 반사판 {refl}, 출입 금지 구역 선분 {len(keepout)}")
    if no_coll:
        print(f"  ! collider 없는 도형 {len(no_coll)}개 - LiDAR 가 못 보고 로봇도 통과함: "
              + ", ".join(no_coll[:5]) + (" ..." if len(no_coll) > 5 else ""))
    if not faces:
        raise SystemExit("LiDAR 높이에서 잘리는 collider 가 없습니다 - --lidar-height 와 collider 를 확인하세요")

    # 2. 경로
    grid = mb.free_space_grid(obstacles, seeds=[tuple(args.seed)] if args.seed else None)
    if grid.get("leaked"):
        print("  ! 자유공간이 바깥과 이어짐 - 경계가 열려 있으면 --seed X Y 로 홀 안쪽 점을 주세요")
    # 홀 쪽을 향하지 않는 면(패널 바깥면, 물체 속)은 관측 대상에서 뺌
    def free_at(x, y):
        i, j = int((x - grid["lo"][0]) / grid["res"]), int((y - grid["lo"][1]) / grid["res"])
        return 0 <= i < grid["free"].shape[0] and 0 <= j < grid["free"].shape[1] and bool(grid["free"][i, j])
    kept = []
    for x1, y1, x2, y2, nx, ny in faces:
        mx, my = (x1 + x2) / 2, (y1 + y2) / 2
        if any(free_at(mx + nx * off, my + ny * off) for off in (0.35, 0.6, 1.0)):
            kept.append([x1, y1, x2, y2])
    print(f"  홀 쪽을 향한 면 {len(kept)} / {len(faces)}")
    faces = mb.merge_collinear(kept, angle_tol_deg=1.5, gap_tol=0.02, min_len=0.05)
    wps, start, rep = mb.coverage_scan_route(faces, grid, robot_radius=args.robot_radius,
                                              view_range=args.view_range,
                                              max_incidence_deg=args.view_incidence)
    print(f"[2/3] 맵핑 경로: {rep['style']}, 노드 {rep['nodes']}, 한 바퀴 {rep['loop_length_m']:.0f} m, "
          f"면 관측 {rep['covered_frac'] * 100:.1f}% (갈 수 있는 곳에서 볼 수 있는 최대 "
          f"{rep['reachable_frac'] * 100:.1f}%)")
    route = os.path.join(out_dir, f"{site}_route.usda")
    env = os.path.join(out_dir, f"{site}_env.usda")
    write_route_layer(route, stage, wps, start)
    write_env_layer(env, route, model)
    with open(os.path.join(out_dir, f"{site}_route.json"), "w") as f:
        json.dump({"model": os.path.relpath(model, HERE), "lidar_height": args.lidar_height,
                   "robot_height": args.robot_height, "start": start,
                   "coverage": {k: v for k, v in rep.items() if k != "options"},
                   "nodes": [{"id": w[0], "name": w[1], "x": w[2], "y": w[3], "heading_deg": w[4],
                              "links": w[5]} for w in wps]}, f, indent=1)
    save_preview(os.path.join(out_dir, f"{site}_route.png"), obstacles, faces, keepout, wps, start, rep)

    # 3. 로봇 합치기 + Isaac Sim
    if not args.robot:
        print(f"[3/3] {os.path.relpath(env, HERE)} (로봇 없음)")
        return
    scene = os.path.join(out_dir, f"{site}_scene.usd")
    scene, _, st, notes = mb.compose_scene(env, mb._resolve(args.robot), scene,
                                            robot_prim=mb.CONFIG["robot_path"],
                                            env_path=mb.CONFIG["env_path"], start_wp=start,
                                            script_dir=mb._resolve(mb.CONFIG["script_dir"]))
    print(f"[3/3] {os.path.relpath(scene, HERE)}: 로봇 {st['name'] if st else '-'} 에서 출발")
    log_name = "scan_log.npz"
    if args.scan_height is not None:
        moved = set_scan_height(scene, args.scan_height)
        log_name = f"scan_log_h{int(round(args.scan_height * 100)):03d}.npz"
        print(f"  LiDAR 높이 {args.scan_height:g} m 로 옮김: " + ", ".join(moved) + f" -> 로그 {log_name}")
    if args.log_name:
        log_name = args.log_name if args.log_name.endswith(".npz") else args.log_name + ".npz"
        print(f"  로그 이름: {log_name}")
    for n in notes:
        print(f"  ! {n}")
    if args.no_launch:
        return
    os.environ["AMR_MAP_OUTPUT_DIR"] = out_dir
    os.environ["AMR_SCAN_LOG_NAME"] = log_name
    convert = None if args.no_convert else (lambda: convert_to_map2(site_dir, out_dir, log_name))
    mb.open_in_isaac_sim(scene, robot_cam=mb.CONFIG["robot_cam"],
                         ext_dir=None if args.no_ext else mb._resolve(mb.CONFIG["ext_dir"]),
                          ext_name=None if args.no_ext else mb.CONFIG["ext_name"],
                          on_exit=convert)


def convert_to_map2(site_dir, out_dir, log_name):
    """주행이 끝나면(창을 닫으면) 스캔 로그로 기준맵을 만든다. 별도 프로세스로 실행."""
    import subprocess
    log = os.path.join(out_dir, log_name)
    if not os.path.exists(log):
        print(f"  ! 스캔 로그가 없어 map2 변환을 건너뜀: {log}")
        return
    print("기준맵 변환 (map2_converter.py) ...")
    subprocess.run([sys.executable, os.path.join(HERE, "core", "map2_converter.py"),
                    "--run", site_dir, "--scan", log], check=False)


if __name__ == "__main__":
    main()
