#!/usr/bin/env python3
"""map2 지도 검증 도구.

1) compare : 기준 지도(수동 map2)와 생성 지도(트윈 map2)의 기하 차이
     python map_eval.py compare manual.map2 generated.map2 -o out_compare
2) scans   : 실제 LiDAR 스캔을 기준으로 여러 지도의 현실 일치도 비교
     python map_eval.py scans scans.csv manual.map2 generated.map2 -o out_scans

필요 패키지: numpy (그림은 matplotlib이 있을 때만 생성)

scans.csv 형식 (헤더 필수, 둘 중 하나)
  - 지도 좌표 점 : scan_id,x,y
  - 로컬 점      : scan_id,pose_x,pose_y,pose_yaw,lx,ly   (yaw: rad, 라이다 좌표계 점)
    로컬 형식에서 라이다 장착 오프셋은 --lidar-offset dx dy dyaw 로 지정
"""
import argparse
import csv
import json
import math
import os
import re
import sys

import numpy as np

try:
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.collections import LineCollection
    HAVE_MPL = True
except Exception:  # matplotlib 없는 환경(예: Isaac Sim python)에서도 수치는 계산
    HAVE_MPL = False


# --------------------------------------------------------------------------- map2 I/O
def read_map2(path, with_circles=False, circle_step=0.05):
    """Localization.Segments -> (N,4) [x1,y1,x2,y2]. 선택적으로 Circles를 다각형 선분으로 추가."""
    txt = open(path, encoding='utf8', errors='replace').read()
    m = re.search(r'Bin Localization\.Segments(.*?)\n\s*~\s*\n', txt, flags=re.S)
    block = m.group(1) if m else txt
    segs = [[float(v) for v in g] for g in
            re.findall(r'Segment id=\d+ p1=(\S+) (\S+) p2=(\S+) (\S+)', block)]
    if with_circles:
        for cx, cy, r in re.findall(r'Circle id=\d+ pos=(\S+) (\S+) (\S+)', txt):
            cx, cy, r = float(cx), float(cy), float(r)
            n = max(8, int(2 * math.pi * r / circle_step))
            a = np.linspace(0, 2 * math.pi, n + 1)
            p = np.c_[cx + r * np.cos(a), cy + r * np.sin(a)]
            segs += np.c_[p[:-1], p[1:]].tolist()
    S = np.asarray(segs, float).reshape(-1, 4)
    if len(S) == 0:
        sys.exit(f'{path}: Localization.Segments 를 찾지 못했습니다.')
    return S


def seg_lengths(S):
    return np.hypot(S[:, 2] - S[:, 0], S[:, 3] - S[:, 1])


def sample_segments(S, step):
    """선분 위를 step 간격으로 샘플링. 반환: 점(M,2), 소속 선분 인덱스(M,), 각 점이 대표하는 길이(M,)."""
    pts, idx, w = [], [], []
    for k, (x1, y1, x2, y2) in enumerate(S):
        L = math.hypot(x2 - x1, y2 - y1)
        n = max(1, int(math.ceil(L / step)))
        t = (np.arange(n) + 0.5) / n
        pts.append(np.c_[x1 + t * (x2 - x1), y1 + t * (y2 - y1)])
        idx.append(np.full(n, k))
        w.append(np.full(n, L / n))
    return np.vstack(pts), np.concatenate(idx), np.concatenate(w)


# --------------------------------------------------------------------------- geometry
def nearest_on_segments(P, S, chunk=4096):
    """각 점 P에서 선분 집합 S까지의 최근접 거리, 최근접점, 선분 인덱스, 선분 단위방향."""
    A, Bv = S[:, :2], S[:, 2:] - S[:, :2]
    BB = np.maximum((Bv ** 2).sum(1), 1e-12)
    dist = np.empty(len(P)); idx = np.empty(len(P), int); Q = np.empty_like(P)
    for s in range(0, len(P), chunk):
        p = P[s:s + chunk, None, :]
        t = np.clip(((p - A) * Bv).sum(2) / BB, 0, 1)
        q = A + t[..., None] * Bv
        d = np.linalg.norm(p - q, axis=2)
        j = d.argmin(1)
        r = np.arange(len(j))
        dist[s:s + chunk], idx[s:s + chunk], Q[s:s + chunk] = d[r, j], j, q[r, j]
    U = Bv / np.sqrt(BB)[:, None]
    return dist, Q, idx, U[idx]


def rot(th):
    c, s = math.cos(th), math.sin(th)
    return np.array([[c, -s], [s, c]])


def icp_point_to_line(P, S, max_corr=0.3, iters=30, w=None):
    """점 P를 선분 지도 S에 맞추는 2D 강체 변환(point-to-line ICP). 반환 (dx, dy, dth, 사용된 점 비율)."""
    w = np.ones(len(P)) if w is None else w
    T = np.zeros(3)
    used = 0.0
    for _ in range(iters):
        Pt = P @ rot(T[2]).T + T[:2]
        d, Q, _, U = nearest_on_segments(Pt, S)
        m = d < max_corr
        used = m.mean()
        if m.sum() < 10:
            break
        N = np.c_[-U[m, 1], U[m, 0]]                       # 선분 법선
        r = ((Pt[m] - Q[m]) * N).sum(1)                    # 부호 있는 거리
        J = np.c_[N, (N[:, 1] * Pt[m, 0] - N[:, 0] * Pt[m, 1])]
        Wm = w[m]
        H = (J * Wm[:, None]).T @ J + 1e-9 * np.eye(3)
        dx = -np.linalg.solve(H, (J * Wm[:, None]).T @ r)
        # 작은 증분을 현재 변환에 합성
        Rinc = rot(dx[2])
        T = np.r_[Rinc @ T[:2] + dx[:2], T[2] + dx[2]]
        if np.abs(dx[:2]).max() < 1e-5 and abs(dx[2]) < 1e-6:
            break
    return T[0], T[1], T[2], used


def apply_T(S, T):
    R = rot(T[2])
    return np.c_[S[:, :2] @ R.T + T[:2], S[:, 2:] @ R.T + T[:2]]


def wstats(d, w):
    o = np.argsort(d); d, w = d[o], w[o]
    cw = np.cumsum(w) / w.sum()
    pct = lambda q: float(d[np.searchsorted(cw, q)])
    return {'mean_cm': 100 * float((d * w).sum() / w.sum()),
            'rms_cm': 100 * float(np.sqrt((d ** 2 * w).sum() / w.sum())),
            'median_cm': 100 * pct(0.5), 'p95_cm': 100 * pct(0.95), 'max_cm': 100 * float(d.max())}


# --------------------------------------------------------------------------- compare
def cmd_compare(a):
    os.makedirs(a.out, exist_ok=True)
    R = read_map2(a.reference, a.circles)
    G = read_map2(a.generated, a.circles)

    # 좌표계 확인: 생성 지도를 기준 지도에 ICP로 맞춰 남은 강체 오차를 보고
    Pg, _, wg = sample_segments(G, a.step)
    T = icp_point_to_line(Pg, R, max_corr=a.icp_corr, w=wg)
    frame = {'dx_cm': 100 * T[0], 'dy_cm': 100 * T[1], 'dtheta_deg': math.degrees(T[2]), 'inlier_frac': T[3]}
    if a.align:
        G = apply_T(G, T)

    Pr, ir, wr = sample_segments(R, a.step)
    Pg, ig, wg = sample_segments(G, a.step)
    d_rg, _, jg, Ug = nearest_on_segments(Pr, G)          # 기준 → 생성 (재현율 쪽)
    d_gr, _, jr, Ur = nearest_on_segments(Pg, R)          # 생성 → 기준 (정밀도 쪽)

    taus = [t / 100 for t in a.tau]
    rec = {f'{int(t*100)}cm': float(wr[d_rg <= t].sum() / wr.sum()) for t in taus}
    pre = {f'{int(t*100)}cm': float(wg[d_gr <= t].sum() / wg.sum()) for t in taus}
    f1 = {k: (2 * rec[k] * pre[k] / (rec[k] + pre[k]) if rec[k] + pre[k] > 0 else 0.0) for k in rec}

    # 방향 오차: 기준 점 중 τ_max 이내로 대응된 점에 대해, 소속 선분 방향과 대응 선분 방향의 각도 차
    Ur_own = (R[ir, 2:] - R[ir, :2]); Ur_own /= np.linalg.norm(Ur_own, axis=1, keepdims=True)
    m = d_rg <= max(taus)
    ang = np.degrees(np.arccos(np.clip(np.abs((Ur_own[m] * Ug[m]).sum(1)), 0, 1)))

    res = {
        'reference': os.path.basename(a.reference), 'generated': os.path.basename(a.generated),
        'segments': {'reference': int(len(R)), 'generated': int(len(G))},
        'total_length_m': {'reference': float(seg_lengths(R).sum()), 'generated': float(seg_lengths(G).sum())},
        'median_segment_length_m': {'reference': float(np.median(seg_lengths(R))), 'generated': float(np.median(seg_lengths(G)))},
        'frame_offset_icp': frame, 'aligned_before_metrics': bool(a.align),
        'dist_reference_to_generated': wstats(d_rg, wr),
        'dist_generated_to_reference': wstats(d_gr, wg),
        'chamfer_mean_cm': 0.5 * (wstats(d_rg, wr)['mean_cm'] + wstats(d_gr, wg)['mean_cm']),
        'recall': rec, 'precision': pre, 'f1': f1,
        'orientation_error_deg': {'mean': float(ang.mean()) if len(ang) else None,
                                  'p95': float(np.percentile(ang, 95)) if len(ang) else None},
        'sampling_step_m': a.step,
    }
    json.dump(res, open(os.path.join(a.out, 'metrics.json'), 'w'), indent=2, ensure_ascii=False)

    # 기준 지도 선분별 오차(어느 벽이 다른지 찾기용)
    with open(os.path.join(a.out, 'reference_segments.csv'), 'w', newline='') as f:
        wcsv = csv.writer(f)
        wcsv.writerow(['seg_index', 'x1', 'y1', 'x2', 'y2', 'length_m', 'mean_dist_cm', 'max_dist_cm',
                       f'covered_frac_{int(max(taus)*100)}cm'])
        for k, s in enumerate(R):
            sel = ir == k
            wcsv.writerow([k, *np.round(s, 4), round(float(seg_lengths(R)[k]), 3),
                           round(100 * float((d_rg[sel] * wr[sel]).sum() / wr[sel].sum()), 2),
                           round(100 * float(d_rg[sel].max()), 2),
                           round(float(wr[sel][d_rg[sel] <= max(taus)].sum() / wr[sel].sum()), 3)])

    print_compare(res)
    if HAVE_MPL:
        plot_compare(a, R, G, Pr, d_rg, Pg, d_gr, wr, wg)
    print(f'\n결과 저장: {os.path.abspath(a.out)}')


def print_compare(r):
    f = r['frame_offset_icp']
    print(f"선분 수        기준 {r['segments']['reference']:>5}   생성 {r['segments']['generated']:>5}")
    print(f"총 길이 (m)    기준 {r['total_length_m']['reference']:>7.1f} 생성 {r['total_length_m']['generated']:>7.1f}")
    print(f"좌표계 잔여 오프셋(ICP): dx {f['dx_cm']:.1f} cm, dy {f['dy_cm']:.1f} cm, dθ {f['dtheta_deg']:.3f}°"
          f"{'  (지표 계산 전에 보정함)' if r['aligned_before_metrics'] else ''}")
    for k, lab in [('dist_reference_to_generated', '기준→생성'), ('dist_generated_to_reference', '생성→기준')]:
        s = r[k]
        print(f"{lab} 거리 (cm): 평균 {s['mean_cm']:.2f}  RMS {s['rms_cm']:.2f}  중앙값 {s['median_cm']:.2f}  "
              f"95% {s['p95_cm']:.2f}  최대 {s['max_cm']:.2f}")
    print(f"Chamfer 평균 (cm): {r['chamfer_mean_cm']:.2f}")
    for k in r['recall']:
        print(f"τ={k:>5}: 재현율 {r['recall'][k]:.3f}  정밀도 {r['precision'][k]:.3f}  F1 {r['f1'][k]:.3f}")
    o = r['orientation_error_deg']
    if o['mean'] is not None:
        print(f"방향 오차 (deg): 평균 {o['mean']:.2f}  95% {o['p95']:.2f}")


def plot_compare(a, R, G, Pr, d_rg, Pg, d_gr, wr, wg):
    vmax = a.vmax / 100
    fig, axs = plt.subplots(1, 2, figsize=(11, 7), sharex=True, sharey=True)
    for ax, (S_other, P, d, title) in zip(axs, [(G, Pr, d_rg, 'Reference, colored by distance to generated'),
                                                 (R, Pg, d_gr, 'Generated, colored by distance to reference')]):
        ax.add_collection(LineCollection(S_other.reshape(-1, 2, 2), colors='#bbbbbb', linewidths=0.8))
        sc = ax.scatter(P[:, 0], P[:, 1], c=np.minimum(d, vmax) * 100, s=3, cmap='viridis', vmin=0, vmax=a.vmax)
        ax.set_title(title, fontsize=10); ax.set_aspect('equal'); ax.grid(alpha=.25)
        ax.set_xlabel('x (m)')
    axs[0].set_ylabel('y (m)')
    cb = fig.colorbar(sc, ax=axs, shrink=0.8); cb.set_label(f'Distance (cm), clipped at {a.vmax:g}')
    fig.savefig(os.path.join(a.out, 'error_map.png'), dpi=160, bbox_inches='tight'); plt.close(fig)

    fig, ax = plt.subplots(figsize=(5, 3.5))
    bins = np.linspace(0, vmax * 100, 41)
    ax.hist(np.minimum(d_rg, vmax) * 100, bins=bins, weights=wr, alpha=.6, label='reference → generated')
    ax.hist(np.minimum(d_gr, vmax) * 100, bins=bins, weights=wg, alpha=.6, label='generated → reference')
    ax.set_xlabel('Distance (cm)'); ax.set_ylabel('Wall length (m)'); ax.legend(fontsize=8); ax.grid(alpha=.25)
    fig.tight_layout(); fig.savefig(os.path.join(a.out, 'distance_hist.png'), dpi=160); plt.close(fig)

    t = np.linspace(0, vmax, 61)
    rec = [wr[d_rg <= x].sum() / wr.sum() for x in t]
    pre = [wg[d_gr <= x].sum() / wg.sum() for x in t]
    fig, ax = plt.subplots(figsize=(5, 3.5))
    ax.plot(t * 100, rec, label='Recall (reference covered)'); ax.plot(t * 100, pre, label='Precision (generated correct)')
    ax.set_xlabel('Tolerance τ (cm)'); ax.set_ylabel('Fraction of wall length'); ax.set_ylim(0, 1.02)
    ax.grid(alpha=.25); ax.legend(fontsize=8)
    fig.tight_layout(); fig.savefig(os.path.join(a.out, 'precision_recall.png'), dpi=160); plt.close(fig)


# --------------------------------------------------------------------------- scans
def load_scans(path, lidar_offset):
    rows = list(csv.DictReader(open(path, encoding='utf8')))
    if not rows:
        sys.exit(f'{path}: 비어 있습니다.')
    cols = set(rows[0])
    scans = {}
    if {'scan_id', 'x', 'y'} <= cols:
        for r in rows:
            scans.setdefault(r['scan_id'], []).append((float(r['x']), float(r['y'])))
        return {k: np.array(v) for k, v in scans.items()}, None
    need = {'scan_id', 'pose_x', 'pose_y', 'pose_yaw', 'lx', 'ly'}
    if not need <= cols:
        sys.exit(f'{path}: 열이 scan_id,x,y 또는 {",".join(sorted(need))} 이어야 합니다.')
    ox, oy, oth = lidar_offset
    poses = {}
    for r in rows:
        k = r['scan_id']
        poses[k] = (float(r['pose_x']), float(r['pose_y']), float(r['pose_yaw']))
        scans.setdefault(k, []).append((float(r['lx']), float(r['ly'])))
    out = {}
    for k, pl in scans.items():
        x, y, th = poses[k]
        L = np.array(pl) @ rot(oth).T + [ox, oy]                  # 라이다 → 로봇
        out[k] = L @ rot(th).T + [x, y]                            # 로봇 → 지도
    return out, poses


def cmd_scans(a):
    os.makedirs(a.out, exist_ok=True)
    scans, _ = load_scans(a.scans, a.lidar_offset)
    maps = {os.path.basename(p): read_map2(p, a.circles) for p in a.maps}
    tau = a.tau / 100
    rows, summary = [], {}
    for mname, S in maps.items():
        all_d = []
        for sid, P in scans.items():
            P = P[np.isfinite(P).all(1)]
            T = icp_point_to_line(P, S, max_corr=a.icp_corr) if a.refine else (0.0, 0.0, 0.0, 1.0)
            Pc = P @ rot(T[2]).T + T[:2]
            d, *_ = nearest_on_segments(Pc, S)
            all_d.append(d)
            rows.append({'map': mname, 'scan_id': sid, 'points': len(P),
                         f'inlier_frac_{a.tau:g}cm': float((d <= tau).mean()),
                         'median_residual_cm': 100 * float(np.median(d)),
                         'mean_inlier_residual_cm': 100 * float(d[d <= tau].mean()) if (d <= tau).any() else None,
                         'pose_correction_cm': 100 * math.hypot(T[0], T[1]),
                         'pose_correction_deg': math.degrees(T[2])})
        D = np.concatenate(all_d)
        summary[mname] = {f'inlier_frac_{a.tau:g}cm': float((D <= tau).mean()),
                          'median_residual_cm': 100 * float(np.median(D)),
                          'mean_inlier_residual_cm': 100 * float(D[D <= tau].mean()) if (D <= tau).any() else None,
                          'p95_residual_cm': 100 * float(np.percentile(D, 95)),
                          'scans': len(scans), 'points': int(len(D))}
    with open(os.path.join(a.out, 'per_scan.csv'), 'w', newline='') as f:
        wcsv = csv.DictWriter(f, fieldnames=list(rows[0])); wcsv.writeheader(); wcsv.writerows(rows)
    json.dump({'tau_cm': a.tau, 'pose_refined_by_icp': bool(a.refine), 'maps': summary},
              open(os.path.join(a.out, 'summary.json'), 'w'), indent=2, ensure_ascii=False)
    print(f"실제 스캔 {len(scans)}개 기준, τ = {a.tau:g} cm{' (스캔별 ICP 위치 보정)' if a.refine else ''}")
    for m, s in summary.items():
        print(f"  {m:<32} 인라이어 {s[f'inlier_frac_{a.tau:g}cm']:.3f}  잔차 중앙값 {s['median_residual_cm']:.2f} cm  "
              f"인라이어 평균 {s['mean_inlier_residual_cm']:.2f} cm  95% {s['p95_residual_cm']:.1f} cm")
    print(f'\n결과 저장: {os.path.abspath(a.out)}')


# --------------------------------------------------------------------------- CLI
def main():
    ap = argparse.ArgumentParser(description='map2 지도 검증 도구')
    sp = ap.add_subparsers(dest='cmd', required=True)

    c = sp.add_parser('compare', help='기준 지도와 생성 지도의 기하 차이')
    c.add_argument('reference'); c.add_argument('generated')
    c.add_argument('-o', '--out', default='out_compare')
    c.add_argument('--step', type=float, default=0.05, help='선분 샘플링 간격 (m)')
    c.add_argument('--tau', type=float, nargs='+', default=[5, 10, 20], help='허용 오차 (cm)')
    c.add_argument('--align', action='store_true', help='지표 계산 전 ICP로 좌표계 오프셋 보정')
    c.add_argument('--icp-corr', type=float, default=0.3, help='ICP 대응 최대 거리 (m)')
    c.add_argument('--circles', action='store_true', help='Localization.Circles 도 포함')
    c.add_argument('--vmax', type=float, default=20, help='그림 색 범위 상한 (cm)')

    s = sp.add_parser('scans', help='실제 스캔 대비 지도별 일치도')
    s.add_argument('scans'); s.add_argument('maps', nargs='+')
    s.add_argument('-o', '--out', default='out_scans')
    s.add_argument('--tau', type=float, default=5, help='인라이어 판정 거리 (cm)')
    s.add_argument('--no-refine', dest='refine', action='store_false', help='스캔별 ICP 위치 보정 끄기')
    s.add_argument('--icp-corr', type=float, default=0.3)
    s.add_argument('--lidar-offset', type=float, nargs=3, default=[0, 0, 0], metavar=('DX', 'DY', 'DYAW'))
    s.add_argument('--circles', action='store_true')

    a = ap.parse_args()
    cmd_compare(a) if a.cmd == 'compare' else cmd_scans(a)


if __name__ == '__main__':
    main()
