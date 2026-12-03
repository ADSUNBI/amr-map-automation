"""가상 맵핑 공용 기능: 맵핑 경로 계산, 로봇 장면 합치기, Isaac Sim 실행.

virtual_driving.py(메인)와 eval/ 의 평가 스크립트가 가져다 쓴다.
직접 실행하는 파일이 아니다. (예전 dxf_to_usd.py 에서 DXF 와 상관없는 부분만 옮김.
DXF 방식 원본은 archive/legacy/dxf_to_usd.py)

  _init_usd()             Isaac Sim(SimulationApp) 시작 후 pxr 불러오기 (Isaac 밖에서는 usd-core)
  free_space_grid()       선분 -> 로봇이 다닐 수 있는 자유공간 격자
  coverage_scan_route()   관측 대상 면을 모두 보는 단순한 한 바퀴 경로
  compose_scene()         로봇 장면(mobile.usd) + 환경 USD -> 주행용 장면
  open_in_isaac_sim()     장면 열기, 뷰 설정, AMR Tools 확장 켜기
"""
from __future__ import annotations

import math
import os
import sys
from collections import defaultdict

CONFIG = {
    "robot": "robots/tr_amr/tr_amr.usd",    # 참고용. 실제로 쓰는 로봇은 virtual_driving.py 의 CONFIG["robot"]
    "script_dir": "robots/scripts",         # script node 스크립트 폴더 (장면 만들 때 경로 다시 연결)
    "robot_path": "/World/simplerobot",
    "env_path": "/World/Environment",       # 환경 USD 를 붙일 위치
    "robot_cam": "/World/simplerobot/front_sensor/sensor_mount/Camera",
    "ext_dir": "exts",                      # AMR Tools 확장 검색 경로
    "ext_name": "amr.tools",
}

# pxr 은 SimulationApp 생성 후에만 import 가능 -> 지연 로드
Gf = Sdf = Usd = UsdGeom = UsdLux = UsdPhysics = None
_SIM_APP = None

MIN_NODE_GAP = 0.6   # m, 이보다 가까운 연속 노드는 합침 (짧은 구간마다 제자리 회전하지 않게)


# ---------------------------------------------------------------- USD / Isaac Sim 준비


def _init_usd(headless=False):
    global Gf, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics, _SIM_APP
    if UsdGeom is not None:
        return _SIM_APP

    SimulationApp = None
    try:
        from isaacsim import SimulationApp
    except ImportError:
        try:
            from omni.isaac.kit import SimulationApp
        except ImportError:
            pass
    if SimulationApp is not None:

        _SIM_APP = SimulationApp({"headless": headless})

    from pxr import Gf as _Gf, Sdf as _Sdf, Usd as _Usd
    from pxr import UsdGeom as _UsdGeom, UsdLux as _UsdLux, UsdPhysics as _UsdPhysics
    Gf, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics = (
        _Gf, _Sdf, _Usd, _UsdGeom, _UsdLux, _UsdPhysics)
    return _SIM_APP

def _enable_extension(ext_dir, ext_name):
    """확장 검색 경로에 등록하고 활성화. 이미 켜져 있으면 그대로 둠."""
    try:
        import omni.kit.app
        manager = omni.kit.app.get_app().get_extension_manager()

        ext_dir = os.path.abspath(ext_dir)
        if not os.path.isdir(ext_dir):
            print(f"  ! 확장 폴더 없음: {ext_dir}")
            return False

        folders = list(manager.get_folders())
        if ext_dir not in folders:
            manager.add_path(ext_dir)

        if manager.is_extension_enabled(ext_name):
            return True

        manager.set_extension_enabled_immediate(ext_name, True)
        return True

    except Exception as exc:
        print(f"  ! 확장 실패: {exc}")
        return False

# ---------------------------------------------------------------- 선분 정리


def _unit(t):
    return math.cos(t), math.sin(t)

def _angle_diff(a, b):
    d = abs(a - b) % math.pi
    return min(d, math.pi - d)

def _collinear(si, sj, ti, tj, ang_tol, lat_tol, gap_tol):
    if _angle_diff(ti, tj) > ang_tol:
        return False

    for (a, t), b in (((si, ti), sj), ((sj, tj), si)):
        dx, dy = _unit(t)
        nx, ny = -dy, dx
        rho = a[0] * nx + a[1] * ny
        if abs(b[0] * nx + b[1] * ny - rho) > lat_tol:
            return False
        if abs(b[2] * nx + b[3] * ny - rho) > lat_tol:
            return False

    dx, dy = _unit(ti)
    pi1, pi2 = si[0] * dx + si[1] * dy, si[2] * dx + si[3] * dy
    pj1, pj2 = sj[0] * dx + sj[1] * dy, sj[2] * dx + sj[3] * dy
    gap = max(min(pj1, pj2) - max(pi1, pi2),
              min(pi1, pi2) - max(pj1, pj2), 0.0)
    return gap <= gap_tol

def _grid_candidates(segs, cell):
    cells = defaultdict(list)
    for i, s in enumerate(segs):
        L = math.dist(s[:2], s[2:])
        n = max(2, int(L / (cell * 0.5)) + 2)
        for k in range(n):
            u = k / (n - 1)
            x = s[0] + (s[2] - s[0]) * u
            y = s[1] + (s[3] - s[1]) * u
            cells[(int(x // cell), int(y // cell))].append(i)
    return cells

def merge_collinear(segs, angle_tol_deg=1.5, gap_tol=0.05, min_len=0.10,
                    lat_tol=0.02):
    """같은 직선 위 조각들을 긴 벽 선분으로 병합 (쌍별 판정 + union-find)."""
    if not segs:
        return []

    n = len(segs)
    ang_tol = math.radians(angle_tol_deg)
    thetas = [math.atan2(s[3] - s[1], s[2] - s[0]) % math.pi for s in segs]
    lengths = [math.dist(s[:2], s[2:]) for s in segs]

    parent = list(range(n))

    def find(a):
        while parent[a] != a:
            parent[a] = parent[parent[a]]
            a = parent[a]
        return a

    cell = max(gap_tol * 4, lat_tol * 4, 0.5)
    for idxs in _grid_candidates(segs, cell).values():
        uniq = sorted(set(idxs))
        for x in range(len(uniq)):
            i = uniq[x]
            for y in range(x + 1, len(uniq)):
                j = uniq[y]
                if find(i) != find(j) and _collinear(
                        segs[i], segs[j], thetas[i], thetas[j],
                        ang_tol, lat_tol, gap_tol):
                    parent[find(j)] = find(i)

    comps = defaultdict(list)
    for i in range(n):
        comps[find(i)].append(i)

    out = []
    for members in comps.values():
        # 길이 가중 평균 방향 (mod pi -> 2배각 평균)
        sx = sum(lengths[i] * math.cos(2 * thetas[i]) for i in members)
        sy = sum(lengths[i] * math.sin(2 * thetas[i]) for i in members)
        t = math.atan2(sy, sx) / 2.0
        dx, dy = _unit(t)
        nx, ny = -dy, dx

        wsum = sum(lengths[i] for i in members) or 1.0
        rho = sum(lengths[i] * ((segs[i][0] + segs[i][2]) / 2 * nx
                                + (segs[i][1] + segs[i][3]) / 2 * ny)
                  for i in members) / wsum
        ox, oy = rho * nx, rho * ny

        spans = sorted(
            (min(s[0] * dx + s[1] * dy, s[2] * dx + s[3] * dy),
             max(s[0] * dx + s[1] * dy, s[2] * dx + s[3] * dy))
            for s in (segs[i] for i in members))

        cur_lo, cur_hi = spans[0]
        merged = []
        for lo, hi in spans[1:]:
            if lo <= cur_hi + gap_tol:
                cur_hi = max(cur_hi, hi)
            else:
                merged.append((cur_lo, cur_hi))
                cur_lo, cur_hi = lo, hi
        merged.append((cur_lo, cur_hi))

        for lo, hi in merged:
            if hi - lo >= min_len:
                out.append([ox + lo * dx, oy + lo * dy,
                            ox + hi * dx, oy + hi * dy])
    return out

# ---------------------------------------------------------------- 자유공간과 맵핑 경로


def free_space_grid(segs, seeds=None, res=0.05, close_gap=0.15):
    """선분 -> 자유공간 격자.

    선을 close_gap 만큼 두껍게 칠해 그보다 좁은 틈(최대 2*close_gap)은 막힌 것으로
    본다. seeds(웨이포인트 좌표)가 있으면 거기서부터 칠하고, 없으면 도면 바깥에서
    칠해 들어간 뒤 칠해지지 않은 내부 영역 중 가장 큰 것(홀)을 자유공간으로 쓴다.
    장애물 속처럼 닫힌 작은 영역은 자유공간에서 빠진다.

    반환 dict: lo, res, occ, free, leaked(자유공간이 바깥까지 이어짐), method
    """
    import numpy as np
    from collections import deque

    pts = [(s[0], s[1]) for s in segs] + [(s[2], s[3]) for s in segs]
    pts += list(seeds or [])
    xy = np.array(pts, dtype=float)
    lo = xy.min(axis=0) - 1.0
    hi = xy.max(axis=0) + 1.0
    w, h = (np.ceil((hi - lo) / res).astype(int) + 1)
    occ = np.zeros((w, h), dtype=bool)
    r = max(1, int(math.ceil(close_gap / res)))
    for x1, y1, x2, y2 in segs:
        n = int(math.dist((x1, y1), (x2, y2)) / (res * 0.5)) + 2
        for k in range(n):
            u = k / (n - 1)
            i = int((x1 + (x2 - x1) * u - lo[0]) / res)
            j = int((y1 + (y2 - y1) * u - lo[1]) / res)
            occ[max(i - r, 0):i + r + 1, max(j - r, 0):j + r + 1] = True

    def flood(starts, allowed):
        mask = np.zeros_like(allowed)
        queue = deque()
        for i, j in starts:
            if 0 <= i < w and 0 <= j < h and allowed[i, j] and not mask[i, j]:
                mask[i, j] = True
                queue.append((i, j))
        while queue:
            i, j = queue.popleft()
            for a, b in ((i + 1, j), (i - 1, j), (i, j + 1), (i, j - 1)):
                if 0 <= a < w and 0 <= b < h and allowed[a, b] and not mask[a, b]:
                    mask[a, b] = True
                    queue.append((a, b))
        return mask

    def touches_border(mask):
        return bool(mask[0, :].any() or mask[-1, :].any()
                    or mask[:, 0].any() or mask[:, -1].any())

    if seeds:
        starts = [(int((x - lo[0]) / res), int((y - lo[1]) / res)) for x, y in seeds]
        free = flood(starts, ~occ)
        return {"lo": lo, "res": res, "occ": occ, "free": free,
                "leaked": touches_border(free), "method": "seeds"}

    border = ([(i, 0) for i in range(w)] + [(i, h - 1) for i in range(w)]
              + [(0, j) for j in range(h)] + [(w - 1, j) for j in range(h)])
    outside = flood(border, ~occ)
    inside = ~occ & ~outside
    free = np.zeros_like(occ)
    best = 0
    todo = inside.copy()
    while todo.any():                       # 내부 영역마다 크기를 재서 가장 큰 것
        i, j = np.argwhere(todo)[0]
        comp = flood([(i, j)], todo)
        todo &= ~comp
        if comp.sum() > best:
            best, free = int(comp.sum()), comp
    return {"lo": lo, "res": res, "occ": occ, "free": free,
            "leaked": best == 0, "method": "interior"}

def _erode(mask, cells):
    """8-이웃 이진 침식을 cells 번."""
    m = mask.copy()
    for _ in range(cells):
        s = m.copy()
        s[1:, :] &= m[:-1, :]; s[:-1, :] &= m[1:, :]
        s[:, 1:] &= m[:, :-1]; s[:, :-1] &= m[:, 1:]
        s[1:, 1:] &= m[:-1, :-1]; s[:-1, :-1] &= m[1:, 1:]
        s[1:, :-1] &= m[:-1, 1:]; s[:-1, 1:] &= m[1:, :-1]
        m = s
    return m

def _largest_component(mask):
    import numpy as np
    from collections import deque
    best = np.zeros_like(mask)
    todo = mask.copy()
    w, h = mask.shape
    while todo.any():
        i, j = np.argwhere(todo)[0]
        comp = np.zeros_like(mask)
        comp[i, j] = True
        todo[i, j] = False
        queue = deque([(i, j)])
        n = 1
        while queue:
            a, b = queue.popleft()
            for c, d in ((a + 1, b), (a - 1, b), (a, b + 1), (a, b - 1)):
                if 0 <= c < w and 0 <= d < h and todo[c, d]:
                    todo[c, d] = False
                    comp[c, d] = True
                    queue.append((c, d))
                    n += 1
        if n > best.sum():
            best = comp
    return best

def wall_visibility(segs, viewpoints, view_range, max_incidence_deg, wall_step=0.1):
    """도면 벽 표면 샘플점이 각 관측점에서 '잘' 보이는지.

    잘 보인다 = 거리 view_range 이내, 입사각(광선과 벽 법선 사이) max_incidence 이하,
    중간에 다른 벽에 가리지 않음. 이 기준이 지도 선분 공분산에 들어가는 관측 품질
    (거리·입사각)과 같다.
    반환: (vis bool[len(viewpoints), n_pts], 샘플점 (n,2), 소속 선분 (n,), 점당 길이 (n,))
    """
    import numpy as np
    S = np.asarray(segs, dtype=float)
    P, N, owner, wlen = [], [], [], []
    for k, (x1, y1, x2, y2) in enumerate(S):
        L = math.hypot(x2 - x1, y2 - y1)
        if L < 1e-6:
            continue
        n = max(1, int(round(L / wall_step)))
        nx, ny = -(y2 - y1) / L, (x2 - x1) / L
        for t in (np.arange(n) + 0.5) / n:
            P.append((x1 + (x2 - x1) * t, y1 + (y2 - y1) * t))
            N.append((nx, ny))
            owner.append(k)
            wlen.append(L / n)
    P, N = np.array(P), np.array(N)
    owner, wlen = np.array(owner), np.array(wlen)
    A, E = S[:, :2], S[:, 2:] - S[:, :2]
    cos_lim = math.cos(math.radians(max_incidence_deg))
    vis = np.zeros((len(viewpoints), len(P)), dtype=bool)
    for i, v in enumerate(np.asarray(viewpoints, dtype=float)):
        D = P - v
        r = np.linalg.norm(D, axis=1)
        ok = (r < view_range) & (np.abs((D * N).sum(1)) > cos_lim * np.maximum(r, 1e-9))
        idx = np.where(ok)[0]
        if not len(idx):
            continue
        Dk = D[idx] * 0.995                       # 자기 벽 바로 앞에서 멈춤
        den = Dk[:, None, 0] * E[None, :, 1] - Dk[:, None, 1] * E[None, :, 0]
        rr = A[None] - v
        with np.errstate(divide="ignore", invalid="ignore"):
            t = (rr[..., 0] * E[None, :, 1] - rr[..., 1] * E[None, :, 0]) / den
            u = (rr[..., 0] * Dk[:, None, 1] - rr[..., 1] * Dk[:, None, 0]) / den
        hit = (t > 1e-4) & (t < 1.0) & (u >= 0.0) & (u <= 1.0)
        hit[np.arange(len(idx)), owner[idx]] = False
        vis[i, idx[~hit.any(1)]] = True
    return vis, P, owner, wlen

def coverage_scan_route(segs, grid, robot_radius=0.8, view_range=8.0,
                        max_incidence_deg=60.0, cand_step=0.5,
                        scan_step=0.5, turn_weight=2.0, node_weight=3.0, simplify=True,
                        loop_offsets=(0.5, 1.0, 1.5, 2.0, 2.5, 3.0, 4.0)):
    """모든 벽이 '잘' 보이도록 관측점을 고르고, 그것들을 한 바퀴 도는 경로로 잇는다.

    맵마다 손으로 경로를 짜지 않기 위한 것이다. 도면을 알고 있으므로 주행 전에
    어디서 어떤 벽이 보이는지 계산할 수 있다.

    1. 후보: 자유공간을 로봇 반경만큼 깎은 영역(가장 큰 연결 영역)에 cand_step 간격.
    2. 가시성: 후보마다 벽 샘플점이 view_range·max_incidence 안에서 가림 없이 보이는지.
    3. 관측점: 아직 못 본 벽을 가장 많이 보는 후보부터 고르기 (탐욕적 집합 덮개).
       로봇이 갈 수 있는 곳에서 보이는 벽을 다 보면 멈춤.
    4. 후보 경로 A (관측점 순회): 격자 최단거리로 최근접 이웃 + 2-opt 닫힌 순회,
       관측점 사이 최단 경로를 직선으로 줄여 꺾이는 점을 중간 노드로 넣음.
    5. 후보 경로 B (가장자리 루프): 벽에서 일정 거리(loop_offsets) 떨어진 영역의
       바깥 경계를 한 바퀴 도는 다각형. 루프에서 안 보이는 벽이 있으면 그것을
       보는 관측점만 곁가지로 끼워 넣음.
    6. 단순화: 로봇은 달리는 내내 스캔하므로 경로 전체에서 본 벽으로 따진다.
       반드시 볼 벽(갈 수 있는 곳에서 볼 수 있는 벽 전부)을 계속 다 보는 한
       노드(또는 연속 2~4개)를 빼고 앞뒤를 직선으로 잇는다.
    7. 선택: 단순함 비용(길이 + turn_weight x 회전 rad + node_weight x 노드 수)이
       가장 작은 후보.

    반환: (waypoints [(id, 이름, x, y, heading(도), [연결])...], 시작 노드 id, report dict)
    """
    import numpy as np
    from collections import deque

    res, lo = grid["res"], grid["lo"]
    safe = _largest_component(_erode(grid["free"], max(1, int(math.ceil(robot_radius / res)))))
    if not safe.any():
        raise SystemExit("로봇 반경 %.2f m 로 갈 수 있는 영역이 없습니다 - --robot-radius 확인"
                         % robot_radius)

    def to_xy(i, j):
        return lo[0] + (i + 0.5) * res, lo[1] + (j + 0.5) * res

    def to_ij(x, y):
        return int((x - lo[0]) / res), int((y - lo[1]) / res)

    def is_safe(x, y):
        i, j = to_ij(x, y)
        return 0 <= i < safe.shape[0] and 0 <= j < safe.shape[1] and bool(safe[i, j])

    # 1-3. 후보, 가시성, 관측점
    step = max(1, int(round(cand_step / res)))
    cand_ij = [(i, j) for i in range(0, safe.shape[0], step)
               for j in range(0, safe.shape[1], step) if safe[i, j]]
    cand = np.array([to_xy(i, j) for i, j in cand_ij])
    vis, P, owner, wlen = wall_visibility(segs, cand, view_range, max_incidence_deg)
    reachable = vis.any(0)
    covered = np.zeros(len(P), dtype=bool)
    chosen = []
    while (reachable & ~covered).any():
        gain = ((vis & ~covered) * wlen).sum(1)
        j = int(gain.argmax())
        if gain[j] <= 0:
            break
        chosen.append(j)
        covered |= vis[j]
    # 탐욕 선택은 앞에서 고른 점이 뒤의 점들로 대체되기도 함 -> 빼도 덮개가 그대로면 제거
    for j in list(reversed(chosen)):
        rest = [c for c in chosen if c != j]
        if rest and (vis[rest].any(0) & reachable).sum() >= (covered & reachable).sum():
            chosen = rest
    covered = vis[chosen].any(0)
    # 탐욕 선택은 앞에서 고른 관측점이 나중 것들에 의해 불필요해질 수 있다.
    # 다른 관측점만으로 같은 벽을 다 보면 빼고, 가까운 두 점은 하나로 대신할 수 있는지 본다.
    def _cover(sel):
        c = np.zeros(len(P), dtype=bool)
        for k in sel:
            c |= vis[k]
        return c
    for j in sorted(chosen, key=lambda k: (vis[k] * wlen).sum()):
        rest = [k for k in chosen if k != j]
        if rest and not (covered & ~_cover(rest)).any():
            chosen = rest
    merged = True
    while merged and len(chosen) > 1:
        merged = False
        for a in range(len(chosen)):
            for b in range(a + 1, len(chosen)):
                ja, jb = chosen[a], chosen[b]
                if math.dist(cand[ja], cand[jb]) > 2.0:
                    continue
                need = vis[ja] | vis[jb]
                others = _cover([k for k in chosen if k not in (ja, jb)])
                need &= ~others
                near = np.where(np.hypot(*(cand - (cand[ja] + cand[jb]) / 2).T) <= 2.0)[0]
                ok = near[~(need & ~vis[near]).any(1)]
                if len(ok):
                    chosen = [k for k in chosen if k not in (ja, jb)] + [int(ok[0])]
                    merged = True
                    break
            if merged:
                break
    covered = _cover(chosen)
    views = [tuple(cand[j]) for j in chosen]

    # 4. 관측점 간 격자 최단거리 (0.1 m 격자, 8-이웃 BFS)
    f = 2 if res < 0.1 else 1
    W, H = safe.shape[0] // f, safe.shape[1] // f
    coarse = safe[:W * f, :H * f].reshape(W, f, H, f).all(axis=(1, 3))
    cres = res * f
    nbrs = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
            (1, 1, 1.414), (1, -1, 1.414), (-1, 1, 1.414), (-1, -1, 1.414)]

    def coarse_cell(x, y):
        i, j = int((x - lo[0]) / cres), int((y - lo[1]) / cres)
        if 0 <= i < W and 0 <= j < H and coarse[i, j]:
            return i, j
        cells = np.argwhere(coarse)          # 가장 가까운 안전 칸으로
        k = ((cells - [i, j]) ** 2).sum(1).argmin()
        return tuple(cells[k])

    def bfs(src):
        import heapq
        dist = np.full((W, H), np.inf)
        parent = np.full((W, H, 2), -1, dtype=np.int32)
        dist[src] = 0.0
        heap = [(0.0, src)]
        while heap:
            d, (i, j) = heapq.heappop(heap)
            if d > dist[i, j]:
                continue
            for di, dj, c in nbrs:
                a, b = i + di, j + dj
                if 0 <= a < W and 0 <= b < H and coarse[a, b] and d + c < dist[a, b]:
                    dist[a, b] = d + c
                    parent[a, b] = (i, j)
                    heapq.heappush(heap, (d + c, (a, b)))
        return dist, parent

    cells = [coarse_cell(x, y) for x, y in views]
    trees = [bfs(c) for c in cells]
    n = len(views)
    Dm = np.array([[trees[a][0][cells[b]] * cres for b in range(n)] for a in range(n)])

    # 닫힌 순회: 최근접 이웃 + 2-opt
    order = [0]
    left = set(range(1, n))
    while left:
        nxt = min(left, key=lambda k: Dm[order[-1], k])
        order.append(nxt)
        left.remove(nxt)

    def tour_len(o):
        return sum(Dm[o[k], o[(k + 1) % len(o)]] for k in range(len(o)))

    improved = n > 3
    while improved:
        improved = False
        for a in range(1, n - 1):
            for b in range(a + 1, n):
                cand_o = order[:a] + order[a:b + 1][::-1] + order[b + 1:]
                if tour_len(cand_o) < tour_len(order) - 1e-9:
                    order, improved = cand_o, True

    # 5. 관측점 사이 경로 -> 직선 단축 -> 노드
    def clear_line(p, q):
        m = int(math.dist(p, q) / res) + 2
        return all(is_safe(p[0] + (q[0] - p[0]) * t / (m - 1),
                           p[1] + (q[1] - p[1]) * t / (m - 1)) for t in range(m))

    def leg(a, b):
        """관측점 a -> b 의 꺾이는 점 목록 (a 포함, b 제외)."""
        parent = trees[b][1]
        path, c = [], cells[a]
        while c != cells[b] and c[0] >= 0:     # b 에서 자란 트리를 a 에서 거슬러 감
            path.append(((c[0] + 0.5) * cres + lo[0], (c[1] + 0.5) * cres + lo[1]))
            c = tuple(parent[c])
        path = [views[a]] + path[1:] + [views[b]]
        out, k = [path[0]], 0
        while k < len(path) - 1:
            far = len(path) - 1
            while far > k + 1 and not clear_line(path[k], path[far]):
                far -= 1
            out.append(path[far])
            k = far
        return out[:-1]

    pts, is_view = [], []
    for k in range(n if n > 1 else 0):
        a, b = order[k], order[(k + 1) % n]
        for m, p in enumerate(leg(a, b)):
            if pts and math.dist(pts[-1], p) < MIN_NODE_GAP:   # 너무 가까운 노드는 하나로
                is_view[-1] = is_view[-1] or m == 0
                continue
            pts.append(p)
            is_view.append(m == 0)
    if len(pts) > 1 and math.dist(pts[0], pts[-1]) < MIN_NODE_GAP:
        is_view[0] = is_view[0] or is_view[-1]
        pts.pop()
        is_view.pop()
    if len(pts) < 2:
        pts, is_view = views * 2 if len(views) == 1 else views, [True] * len(views)
    tour_pts, tour_flags = pts, is_view
    must = covered.copy()            # 반드시 볼 벽 = 갈 수 있는 곳에서 볼 수 있는 벽 전부
    edge_cache = {}

    def edge_vis(p, q):
        """p -> q 직선을 달리며 scan_step 마다 스캔할 때 '잘' 보이는 벽 샘플."""
        key = (p, q) if p <= q else (q, p)
        if key not in edge_cache:
            k = max(2, int(math.dist(p, q) / scan_step) + 1)
            samp = [(p[0] + (q[0] - p[0]) * t / (k - 1), p[1] + (q[1] - p[1]) * t / (k - 1))
                    for t in range(k)]
            edge_cache[key] = wall_visibility(segs, samp, view_range,
                                              max_incidence_deg)[0].any(0)
        return edge_cache[key]

    def loop_seen(q):
        seen = np.zeros(len(P), dtype=bool)
        for k in range(len(q)):
            seen |= edge_vis(q[k], q[(k + 1) % len(q)])
        return seen

    def turn(a, b, c):
        h1 = math.atan2(b[1] - a[1], b[0] - a[0])
        h2 = math.atan2(c[1] - b[1], c[0] - b[0])
        return abs((h2 - h1 + math.pi) % (2 * math.pi) - math.pi)

    def loop_cost(q):
        """단순함 비용 = 길이 + turn_weight x 회전량(rad) + node_weight x 노드 수.
        노드마다 감속·정지·제자리 회전이 생기므로 노드가 적고 곧은 경로가 싸다."""
        m_ = len(q)
        return node_weight * m_ + sum(math.dist(q[k], q[(k + 1) % m_])
                   + turn_weight * turn(q[(k - 1) % m_], q[k], q[(k + 1) % m_])
                   for k in range(m_))

    def node_cost(q, k):
        m_ = len(q)
        a, b, c = q[(k - 1) % m_], q[k], q[(k + 1) % m_]
        d0, d1 = q[(k - 2) % m_], q[(k + 2) % m_]
        with_k = (math.dist(a, b) + math.dist(b, c)
                  + turn_weight * (turn(d0, a, b) + turn(a, b, c) + turn(b, c, d1)))
        without = math.dist(a, c) + turn_weight * (turn(d0, a, c) + turn(a, c, d1))
        return with_k - without + node_weight + (10.0 if min(math.dist(a, b), math.dist(b, c)) < MIN_NODE_GAP else 0.0)

    def simplify_loop(q, flags):
        """must 를 계속 다 보는 한, 비용이 가장 많이 줄어드는 노드부터 빼고 앞뒤를 직선으로."""
        q, flags = list(q), list(flags)
        target = must & loop_seen(q)     # 지금 보는 must 는 하나도 잃지 않게
        while simplify and len(q) > 3:
            m_ = len(q)
            edges = [edge_vis(q[k], q[(k + 1) % m_]) for k in range(m_)]
            best = None
            for k in sorted(range(m_), key=lambda k: -node_cost(q, k)):
                a, c = q[(k - 1) % m_], q[(k + 1) % m_]
                if node_cost(q, k) <= 0 or not clear_line(a, c):
                    continue
                seen = edge_vis(a, c).copy()
                for e in range(m_):
                    if e not in ((k - 1) % m_, k):
                        seen |= edges[e]
                if not (target & ~seen).any():
                    best = k
                    break
            if best is None:
                # 한 개씩으로는 안 되면 연속 2~4개를 한꺼번에 빼고 직선으로 (지그재그 펴기)
                for run in (2, 3, 4):
                    for k in range(m_):
                        if m_ - run < 3:
                            break
                        drop = [(k + r) % m_ for r in range(run)]
                        a, c = q[(k - 1) % m_], q[(k + run) % m_]
                        rest = [q[i] for i in range(m_) if i not in drop]
                        if loop_cost(rest) >= loop_cost(q) or not clear_line(a, c):
                            continue
                        if not (target & ~loop_seen(rest)).any():
                            best = drop
                            break
                    if best is not None:
                        break
                if best is None:
                    break
                for i in sorted(best, reverse=True):
                    del q[i]
                    del flags[i]
                continue
            del q[best]
            del flags[best]
        return q, flags

    def shortcut(path):
        out, k = [path[0]], 0
        while k < len(path) - 1:
            far = len(path) - 1
            while far > k + 1 and not clear_line(path[k], path[far]):
                far -= 1
            out.append(path[far])
            k = far
        return out

    def trace(parent, start, goal_cell):
        """parent 트리(goal 에서 자람)를 start 칸에서 거슬러 goal 까지 (좌표 목록)."""
        path, c = [], start
        while c != goal_cell and c[0] >= 0:
            path.append(((c[0] + 0.5) * cres + lo[0], (c[1] + 0.5) * cres + lo[1]))
            c = tuple(parent[c])
        return path

    def add_detours(q, flags):
        """루프에서 안 보이는 must 벽이 있으면, 그것을 가장 많이 보는 관측점을
        루프의 가장 싸게 들를 수 있는 구간에 끼워 넣는다 (곁가지 왕복 포함)."""
        q, flags = list(q), list(flags)
        for _ in range(60):
            miss = must & ~loop_seen(q)
            if not miss.any():
                break
            gain = ((vis & miss[None, :]) * wlen).sum(1)
            j = int(gain.argmax())
            if gain[j] <= 0:
                break
            v = tuple(cand[j])
            vc = coarse_cell(*v)
            dist, parent = bfs(vc)
            m_ = len(q)
            cells_q = [coarse_cell(*p) for p in q]
            e = min(range(m_), key=lambda e: dist[cells_q[e]] + dist[cells_q[(e + 1) % m_]]
                    - math.dist(q[e], q[(e + 1) % m_]) / cres)
            a, b = q[e], q[(e + 1) % m_]
            go = shortcut([a] + trace(parent, cells_q[e], vc)[1:] + [v])
            back = shortcut([b] + trace(parent, cells_q[(e + 1) % m_], vc)[1:] + [v])[::-1]
            mid = go[1:] + back[1:-1]
            q = q[:e + 1] + mid + q[e + 1:]
            flags = flags[:e + 1] + [p == v for p in mid] + flags[e + 1:]
        return q, flags

    def _trace_outer(mask):
        """연결 영역 바깥 경계 칸을 순서대로 (Moore 이웃 추적)."""
        pad = np.pad(mask, 1)
        s = tuple(np.argwhere(pad)[0])
        dirs = [(-1, 0), (-1, 1), (0, 1), (1, 1), (1, 0), (1, -1), (0, -1), (-1, -1)]
        out, cur, bdir = [s], s, 0
        for _ in range(4 * int(pad.sum()) + 8):
            for k in range(1, 9):
                d = (bdir + k) % 8
                nxt = (cur[0] + dirs[d][0], cur[1] + dirs[d][1])
                if pad[nxt]:
                    break
            else:
                return [(s[0] - 1, s[1] - 1)]
            back = (cur[0] + dirs[(d - 1) % 8][0] - nxt[0], cur[1] + dirs[(d - 1) % 8][1] - nxt[1])
            bdir = dirs.index(back) if back in dirs else 0
            if nxt == s and len(out) > 2:
                break
            out.append(nxt)
            cur = nxt
        return [(i - 1, j - 1) for i, j in out]

    def dp_closed(poly, tol):
        """닫힌 폴리곤 Douglas-Peucker. 직선이 안전 영역을 벗어나면 더 쪼갬."""
        def dp(seq):
            a, b = seq[0], seq[-1]
            if len(seq) <= 2:
                return [a, b]
            L = math.dist(a, b) or 1e-9
            dev = [abs((b[0] - a[0]) * (a[1] - p[1]) - (a[0] - p[0]) * (b[1] - a[1])) / L
                   for p in seq[1:-1]]
            k = int(np.argmax(dev)) + 1
            if dev[k - 1] <= tol and clear_line(a, b):
                return [a, b]
            return dp(seq[:k + 1])[:-1] + dp(seq[k:])
        far = max(range(len(poly)), key=lambda k: math.dist(poly[0], poly[k]))
        out = dp(poly[:far + 1])[:-1] + dp(poly[far:] + [poly[0]])[:-1]
        return out

    # A. 관측점 순회 경로를 단순화
    routes = [("관측점 순회", *simplify_loop(tour_pts, tour_flags))]

    # B. 벽에서 일정 거리 떨어진 '한 바퀴' 루프 + 부족한 곳만 곁가지.
    #    사람이 맵핑할 때처럼 홀 가장자리를 한 바퀴 도는 것이 가장 단순한 경로다.
    for off in loop_offsets:
        region = _largest_component(_erode(coarse, max(0, int(round(off / cres)))))
        if region.sum() * cres * cres < 4.0:
            break
        ring = [((i + 0.5) * cres + lo[0], (j + 0.5) * cres + lo[1])
                for i, j in _trace_outer(region)]
        if len(ring) < 8:
            continue
        loop = dp_closed(ring, 0.25)
        if len(loop) < 3:
            continue
        loop, flags = add_detours(loop, [False] * len(loop))
        loop, flags = simplify_loop(loop, flags)
        routes.append(("가장자리 루프 (벽에서 %.1f m)" % (robot_radius + off), loop, flags))

    def score(r):
        seen = loop_seen(r[1])
        return (int((must & ~seen).sum() > 0.003 * len(P)), loop_cost(r[1]))
    style, pts, is_view = min(routes, key=score)
    route_options = [{"style": r[0], "nodes": len(r[1]),
                      "length_m": round(sum(math.dist(r[1][k], r[1][(k + 1) % len(r[1])])
                                            for k in range(len(r[1]))), 1),
                      "cost": round(loop_cost(r[1]), 1),
                      "covered_frac": round(float(wlen[loop_seen(r[1])].sum() / wlen.sum()), 4),
                      "xy": [[round(x, 3), round(y, 3)] for x, y in r[1]]}
                     for r in routes]

    m_ = len(pts)
    path_seen = loop_seen(pts)
    turns = [math.degrees(turn(pts[(k - 1) % m_], pts[k], pts[(k + 1) % m_])) for k in range(m_)]

    waypoints = []
    m = len(pts)
    for k, (x, y) in enumerate(pts):
        nx_, ny_ = pts[(k + 1) % m]
        heading = math.degrees(math.atan2(ny_ - y, nx_ - x))
        links = sorted({(k - 1) % m + 1, (k + 1) % m + 1} - {k + 1})
        name = ("V%d" % (k + 1)) if is_view[k] else str(k + 1)
        waypoints.append((k + 1, name, x, y, heading, links))

    report = {
        "wall_length_m": float(wlen.sum()),
        "reachable_frac": float(wlen[reachable].sum() / wlen.sum()),
        "covered_frac": float(wlen[path_seen].sum() / wlen.sum()),
        "viewpoints": len(views),
        "nodes": len(waypoints),
        "style": style,
        "options": route_options,
        "turns_over_20deg": int(sum(t > 20.0 for t in turns)),
        "total_turn_deg": float(sum(turns)),
        "loop_length_m": float(sum(math.dist(pts[k], pts[(k + 1) % m]) for k in range(m))),
        "unseen_segments": sorted({int(o) for o in owner[~reachable]}),
        "criterion": {"range_m": view_range, "incidence_deg": max_incidence_deg,
                      "robot_radius_m": robot_radius},
        "view_xy": [list(v) for v in views],
    }
    return waypoints, 1, report

# ---------------------------------------------------------------- 경로 노드


def add_waypoint(stage, nid, name, x, y, heading_deg, links=(), one_way=(),
                 size=0.5):
    """주행 노드. 마커는 purpose=guide 라 벽 추출에서 제외됨."""
    path = f"/Environment/Waypoints/WP{nid}"
    xform = UsdGeom.Xform.Define(stage, path)
    xf = UsdGeom.Xformable(xform)
    xf.AddTranslateOp().Set(Gf.Vec3d(x, y, 0.0))
    xf.AddRotateZOp().Set(float(heading_deg))

    prim = xform.GetPrim()
    prim.CreateAttribute("ant:nodeId", Sdf.ValueTypeNames.Int).Set(int(nid))
    prim.CreateAttribute("ant:name", Sdf.ValueTypeNames.String).Set(str(name))
    if links:
        prim.CreateAttribute("ant:linksTo", Sdf.ValueTypeNames.IntArray).Set(
            [int(v) for v in links])
    if one_way:
        prim.CreateAttribute("ant:linksOneWay",
                             Sdf.ValueTypeNames.IntArray).Set(
            [int(v) for v in one_way])

    body = UsdGeom.Cylinder.Define(stage, path + "/Marker")
    body.GetRadiusAttr().Set(size * 0.25)
    body.GetHeightAttr().Set(0.05)
    body.GetAxisAttr().Set("Z")
    UsdGeom.Xformable(body).AddTranslateOp().Set(Gf.Vec3d(0, 0, 0.03))
    UsdGeom.Imageable(body).CreatePurposeAttr().Set(UsdGeom.Tokens.guide)

    tip = UsdGeom.Cone.Define(stage, path + "/Heading")
    tip.GetRadiusAttr().Set(size * 0.18)
    tip.GetHeightAttr().Set(size * 0.6)
    tip.GetAxisAttr().Set("X")
    UsdGeom.Xformable(tip).AddTranslateOp().Set(Gf.Vec3d(size * 0.7, 0, 0.03))
    UsdGeom.Imageable(tip).CreatePurposeAttr().Set(UsdGeom.Tokens.guide)

    return xform

# ---------------------------------------------------------------- 로봇 장면 합치기


def _world_xy(prim):
    t = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(0).ExtractTranslation()
    return float(t[0]), float(t[1])

def _world_yaw(prim):
    r = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(0).ExtractRotationMatrix()
    return math.atan2(r[0][1], r[0][0])

def _collect_waypoints(stage, env_path):
    scope = stage.GetPrimAtPath(env_path + "/Waypoints")
    if not scope or not scope.IsValid():
        return []

    found = []
    for child in scope.GetChildren():
        x, y = _world_xy(child)
        nid = None
        a = child.GetAttribute("ant:nodeId")
        if a and a.IsValid() and a.Get() is not None:
            nid = int(a.Get())
        found.append({"name": child.GetName(), "id": nid,
                      "x": x, "y": y, "yaw": _world_yaw(child)})

    key = (lambda w: w["id"]) if all(w["id"] is not None for w in found) \
        else (lambda w: w["name"])
    found.sort(key=key)
    return found

def _wall_clearance(stage, env_path, x, y):
    scope = stage.GetPrimAtPath(env_path + "/Walls")
    if not scope or not scope.IsValid():
        return float("inf")

    cache = UsdGeom.BBoxCache(0, [UsdGeom.Tokens.default_])
    best = float("inf")
    for child in scope.GetChildren():
        rng = cache.ComputeWorldBound(child).ComputeAlignedRange()
        if rng.IsEmpty():
            continue
        lo, hi = rng.GetMin(), rng.GetMax()
        dx = max(lo[0] - x, 0.0, x - hi[0])
        dy = max(lo[1] - y, 0.0, y - hi[1])
        best = min(best, math.hypot(dx, dy))
    return best

def _relink_script_nodes(stage, script_dir):
    """OmniGraph script node 의 scriptPath 를 이 저장소의 robots/scripts 폴더로 재연결.

    로봇 씬에 저장된 경로는 씬을 만든 PC 기준이라, 그대로 두면 다른 PC 에서는
    스크립트를 찾지 못함. 파일 이름만 보고 script_dir 아래 같은 이름으로 바꾼다.
    """
    script_dir = os.path.abspath(script_dir)
    linked, missing = [], []
    for prim in stage.Traverse():
        attr = prim.GetAttribute("inputs:scriptPath")
        if not attr or not attr.HasAuthoredValue():
            continue
        old = attr.Get()
        if not old:
            continue
        name = os.path.basename(str(old).replace("\\", "/"))
        new = os.path.join(script_dir, name)
        if os.path.exists(new):
            attr.Set(new.replace(os.sep, "/"))
            linked.append(name)
        else:
            missing.append(name)
    return linked, missing

def compose_scene(map_path, robot_path, scene_path,
                  robot_prim="/World/simplerobot",
                  env_path="/World/Environment", start_wp=1,
                  script_dir=None):
    """로봇 씬 복사본에 맵을 reference 로 얹고 로봇을 웨이포인트에 배치.

    로봇 씬을 바탕으로 하는 이유: PhysicsScene, articulation, OmniGraph 가
    전부 절대 경로를 참조하므로 그쪽을 유지해야 함.
    """
    import shutil

    shutil.copyfile(robot_path, scene_path)
    stage = Usd.Stage.Open(scene_path)
    if stage is None:
        raise SystemExit(f"로봇 씬을 열 수 없습니다: {scene_path}")

    notes = []

    # 맵 reference (Clear 로 재실행시 중복 방지. Reload() 금지 - 편집이 날아감)
    env = stage.GetPrimAtPath(env_path)
    if not env or not env.IsValid():
        env = UsdGeom.Xform.Define(stage, env_path).GetPrim()
        notes.append(f"{env_path} 생성")

    # 맵은 도면 좌표 그대로 놓아야 함. 로봇 씬에 남은 이동/회전이 있으면
    # 벽·웨이포인트가 함께 밀려서, 만들어지는 map2 가 실제 공장 좌표와 어긋남.
    env_xf = UsdGeom.Xformable(env)
    if env_xf.GetOrderedXformOps():
        moved = env_xf.ComputeLocalToWorldTransform(0).ExtractTranslation()
        env_xf.ClearXformOpOrder()
        for attr in env.GetAttributes():
            if attr.GetName().startswith("xformOp:"):
                env.RemoveProperty(attr.GetName())
        if any(abs(v) > 1e-6 for v in moved):
            notes.append(f"{env_path} 이동값 ({moved[0]:.2f}, {moved[1]:.2f}) "
                         "제거 - 맵을 도면 좌표에 맞춤")

    rel = os.path.relpath(os.path.abspath(map_path),
                          os.path.dirname(os.path.abspath(scene_path)))
    rel = rel.replace(os.sep, "/")
    if not rel.startswith("."):
        rel = "./" + rel

    refs = env.GetReferences()
    refs.ClearReferences()
    refs.AddReference(assetPath=rel)

    if not stage.GetPrimAtPath(env_path + "/Walls").IsValid():
        notes.append("Walls 없음 - 맵 defaultPrim 확인")

    # PhysicsScene 은 /World 직속이어야 함 (아니면 라이다·구동 등록 실패)
    world = stage.GetPrimAtPath("/World")
    if not any(c.IsA(UsdPhysics.Scene) for c in world.GetChildren()):
        stray = [p for p in stage.Traverse() if p.IsA(UsdPhysics.Scene)]
        if stray:
            notes.append(f"PhysicsScene 이 {stray[0].GetPath()} - "
                         "/World 직속으로 옮기세요 (라이다·구동 실패 원인)")
        else:
            UsdPhysics.Scene.Define(stage, "/World/PhysicsScene")
            notes.append("PhysicsScene 생성")

    # 벽 collider (raycast 라이다는 collider 만 감지)
    walls = stage.GetPrimAtPath(env_path + "/Walls")
    if walls and walls.IsValid():
        kids = list(walls.GetChildren())
        bare = sum(1 for c in kids if not c.HasAPI(UsdPhysics.CollisionAPI))
        if bare:
            notes.append(f"collider 없는 벽 {bare}/{len(kids)} - 라이다 미감지")

    # 바닥이 도면을 덮는지
    ground = stage.GetPrimAtPath("/World/GroundPlane")
    if ground and ground.IsValid() and walls and walls.IsValid():
        cache = UsdGeom.BBoxCache(0, [UsdGeom.Tokens.default_])
        g = cache.ComputeWorldBound(ground).ComputeAlignedRange()
        w = cache.ComputeWorldBound(walls).ComputeAlignedRange()
        if not g.IsEmpty() and not w.IsEmpty():
            glo, ghi = g.GetMin(), g.GetMax()
            wlo, whi = w.GetMin(), w.GetMax()
            if (wlo[0] < glo[0] or wlo[1] < glo[1]
                    or whi[0] > ghi[0] or whi[1] > ghi[1]):
                notes.append(
                    f"도면 {whi[0]-wlo[0]:.1f}x{whi[1]-wlo[1]:.1f}m > "
                    f"바닥 {ghi[0]-glo[0]:.1f}x{ghi[1]-glo[1]:.1f}m - "
                    "GroundPlane 을 키우세요")

    # 로봇 배치 (원래 z 유지 -> 바퀴가 바닥에 붙음)
    start = None
    waypoints = _collect_waypoints(stage, env_path)
    robot = stage.GetPrimAtPath(robot_prim)

    if not robot or not robot.IsValid():
        notes.append(f"로봇 prim 없음: {robot_prim}")
    elif not waypoints:
        notes.append("웨이포인트 없음 - 로봇 위치 유지")
    else:
        start = next((w for w in waypoints if w["id"] == start_wp), None)
        if start is None:
            start = waypoints[0]
            notes.append(f"WP{start_wp} 없음 -> {start['name']} 사용")

        z = float(UsdGeom.Xformable(robot)
                  .ComputeLocalToWorldTransform(0).ExtractTranslation()[2])
        xf = UsdGeom.Xformable(robot)
        xf.ClearXformOpOrder()      # 기존 translate 위에 쌓이지 않게
        xf.AddTranslateOp().Set(Gf.Vec3d(start["x"], start["y"], z))
        xf.AddRotateZOp().Set(math.degrees(start["yaw"]))

        clear = _wall_clearance(stage, env_path, start["x"], start["y"])
        if clear < 0.6:
            notes.append(f"{start['name']} 가 벽에서 {clear:.2f}m ")

    if script_dir:
        linked, missing = _relink_script_nodes(stage, script_dir)
        if missing:
            notes.append(f"script node 파일 없음 ({script_dir}): "
                         + ", ".join(missing))
        elif not linked:
            notes.append("script node 없음 - 주행·스캔이 동작하지 않음")

    stage.GetRootLayer().Save()
    return scene_path, waypoints, start, notes

# ---------------------------------------------------------------- Isaac Sim 실행


def _set_top_view():
    import omni.usd
    from omni.kit.viewport.utility import get_active_viewport

    stage = omni.usd.get_context().get_stage()
    bbox = UsdGeom.BBoxCache(
        Usd.TimeCode.Default(),
        [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])

    # 합쳐진 씬(/World/Environment)과 맵 단독(/Environment) 둘 다 지원
    root = None
    for p in ("/World/Environment", "/Environment"):
        prim = stage.GetPrimAtPath(p)
        if prim and prim.IsValid():
            root = prim
            break
    if root is None:
        return

    rng = bbox.ComputeWorldBound(root).ComputeAlignedRange()
    if rng.IsEmpty():
        return

    lo, hi = rng.GetMin(), rng.GetMax()
    cx, cy = (lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2
    span = max(hi[0] - lo[0], hi[1] - lo[1])

    cam_path = str(root.GetPath()) + "/TopCamera"
    cam = UsdGeom.Camera.Define(stage, cam_path)
    xf = UsdGeom.Xformable(cam)
    xf.ClearXformOpOrder()
    xf.AddTranslateOp().Set(Gf.Vec3d(cx, cy, span * 1.2))
    cam.CreateFocalLengthAttr(24.0)
    cam.CreateClippingRangeAttr(Gf.Vec2f(0.1, span * 10))

    vp = get_active_viewport()
    if vp:
        vp.camera_path = cam_path

def _open_second_viewport(app, camera_path):
    """두 번째 뷰포트를 띄워 로봇 카메라를 물린다."""
    import omni.usd
    from omni.kit.viewport.utility import create_viewport_window

    stage = omni.usd.get_context().get_stage()
    if not stage.GetPrimAtPath(camera_path).IsValid():
        print(f"  ! 로봇 카메라 없음: {camera_path}")
        return

    win = create_viewport_window("Robot Camera", width=520, height=380)
    for _ in range(10):
        app.update()

    win.viewport_api.camera_path = camera_path
    # 탑뷰 옆에 붙여 두 화면을 나란히
    try:
        import omni.ui as ui
        win.dock_in(ui.Workspace.get_window("Viewport"),
                    ui.DockPosition.RIGHT, 0.5)
    except Exception:
        pass

def open_in_isaac_sim(usd_path, top_view=True, robot_cam_view=True,
                      robot_cam=None, ext_dir=None, ext_name=None, on_exit=None):
    app = _SIM_APP
    if app is None:
        raise SystemExit("Isaac Sim 을 찾을 수 없습니다. ")

    abs_path = os.path.abspath(usd_path)
    print(f"실행: {os.path.basename(abs_path)}")

    import omni.usd
    import carb.settings
    st = carb.settings.get_settings()
    st.set_bool("/app/omni.graph.scriptnode/opt_in", True)
    st.set_bool("/app/omni.graph.scriptnode/enable_opt_in", False)
    omni.usd.get_context().open_stage(abs_path)

    for _ in range(120):
        app.update()

    if ext_dir and ext_name:
        _enable_extension(ext_dir, ext_name)
        for _ in range(30):
            app.update()

    if top_view:
        try:
            _set_top_view()
        except Exception as exc:
            print(f"  ! 탑뷰 실패: {exc}")

    if robot_cam_view and robot_cam:
        try:
            _open_second_viewport(app, robot_cam)
        except Exception as exc:
            print(f"  ! 뷰포트2 실패: {exc}")

    import omni.timeline
    for _ in range(30):
        app.update()
    omni.timeline.get_timeline_interface().play()

    while app.is_running():
        app.update()
    if on_exit is not None:          # 창을 닫은 뒤, Isaac Sim 을 끄기 전에 (예: map2 변환)
        try:
            on_exit()
        except Exception as exc:
            print(f"  ! 종료 후 작업 실패: {exc}")
    app.close()

# ---------------------------------------------------------------- 경로


def _resolve(path):
    if not path or os.path.isabs(path):
        return path
    # 상대 경로는 저장소 루트(map/) 기준. 이 파일은 map/core/ 에 있다
    return os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), path)
