"""가상 맵 검증을 한 번에: 스캔 로그 -> 맵 -> 수동 맵(Mman)과 전체·부분별(mm) 비교.

논문 검증 두 축을 그대로 계산한다.
  E1 가상 대 현실: 가상 주행 맵(Mvirt)과 모델 단면 맵(Mslice)을 수동 맵(Mman)과 비교.
     실주행 스캔(CSV)이 있으면 같은 변환기로 실측 스캔 맵(Mreal)도 만들어 함께 비교하고,
     실제 스캔을 각 맵 위에서 위치 추정해 측위 차이(cm)도 낸다.
  E2 라이다 높이: 높이만 바꿔 돌린 로그들(--logs z025=... z050=...)을 같은 방식으로 비교.

사용 (Isaac Sim 폴더에서, pxr 필요)
  python.bat eval/evaluate_maps.py                                            # output/tr 의 scan_log*.npz 전부
  python.bat eval/evaluate_maps.py --logs Mvirt=output/tr/scan_log_2lidar.npz z050=output/tr/scan_log_z050.npz
  python.bat experiments/evaluate_maps.py --real-scans real_scans.csv       # 실주행 데이터 추가

결과 (output/tr/eval/)
  summary.csv        맵별 전체 지표 (중앙값·p95 mm, 재현율·정밀도·F1 @10 cm, 좌표계 오프셋)
  parts_mm.csv       부분별(외곽 북·서·남·동, 설비 E1..) 중앙값·p95·최대 mm, 50 mm 이내 비율
  localization.csv   스캔을 각 맵에 맞췄을 때 위치 오차 (가상 로그는 참값 대비, 실제 스캔은 AMR 보고 위치 대비)
  <이름>.map2        생성 맵 (AMR 임포트 형식, 경로 노드 포함)
  parts_<이름>.png   부분별 mm 라벨 지도

실주행 스캔 CSV 형식 (한 줄 = 한 점)
  scan_id, pose_x, pose_y, pose_yaw, sensor_x, sensor_y, sensor_yaw, angle, range
    pose_*   그 스캔 때 AMR 이 보고한 위치 (m, rad, 현재 맵 기준)
    sensor_* 로봇 중심 기준 스캐너 위치·방향 (m, rad)  - 앞 (0.62, 0, 0), 뒤 (-0.62, 0, pi)
    angle    스캐너 기준 빔 각도 (rad), range 거리 (m, 반사 없음은 빼거나 0)
"""
import argparse
import csv
import glob
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))   # map/ (이 파일은 map/eval/ 에 있음)
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "core"))   # map_builder
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

CONFIG = {
    "model": "sites/tr/tr.usda",
    "manual": "TR_output_1021_new.map2",        # 수동 맵 Mman
    "robot": "robots/tr_amr/tr_amr.usd",
    "run": "output/tr",
    "one_loop": True,                            # 로그에서 경로 한 바퀴만 사용 (같은 조건 비교)
    "loc_every": 6,                              # 측위 시험에 쓸 스캔 간격
    "loc_noise": (0.10, 2.0),                    # 시작 위치를 이만큼 흐트러뜨림 (m, deg)
}


# ------------------------------------------------------------------ 맵 만들기

def load_log(path, one_loop, loop_len):
    """scan_log.npz -> map2_converter 의 scans (한 바퀴만 자를 수 있음)."""
    import map2_converter as s2m
    d = np.load(path)
    p = d["poses"].astype(float)
    n = len(p)
    if one_loop and loop_len:
        step = np.r_[0, np.hypot(*np.diff(p[:, :2], axis=0).T)]
        step[step > 2] = 0
        cum = np.cumsum(step)
        back = np.where((cum > loop_len * 0.9) & (np.hypot(p[:, 0] - p[0, 0], p[:, 1] - p[0, 1]) < 1.5))[0]
        if len(back):
            n = back[0] + 1
            while n < len(p) and np.allclose(p[n, :2], p[n - 1, :2]):
                n += 1
    c = d["counts"][:n]
    k = int(c.sum())
    tmp = path + ".tmp_eval.npz"
    extra = {"sensor_xy": d["sensor_xy"][:n]} if "sensor_xy" in d else {}
    np.savez(tmp, poses=d["poses"][:n], counts=c, points=d["points"][:k],
             lidar_offset=d["lidar_offset"] if "lidar_offset" in d else np.zeros(2), **extra)
    scans, _ = s2m.load_scans(tmp)
    os.remove(tmp)
    return scans, d, n


def build_map(scans):
    import map2_converter as s2m
    pts, _, src = s2m.flatten(scans)
    origins = np.array([s["origin"] for s in scans])
    segs = s2m.extract_segments(pts, seed=0)
    for sg in segs:
        s2m.orient_segment(sg, pts, origins, src)
        sg["cov"], sg["viewpoints"], sg["incidence"] = s2m.segment_covariance(sg, pts, origins, src)
    return segs


def as_array(segs):
    return np.array([[*s["p1"], *s["p2"]] for s in segs]).reshape(-1, 4)


def slice_map(stage, lidar_h, robot_h):
    """모델 단면 맵 Mslice: 라이다 높이 단면 중 홀 쪽을 향한 면 (virtual_driving 과 같은 규칙)."""
    import map_builder as mb
    import virtual_driving as vm
    items, keepout = vm.collect_geometry(stage)
    obst, faces = [], []
    for it in items:
        if not it["collider"]:
            continue
        for z in (0.03, 0.10, lidar_h, robot_h - 0.01):
            obst += vm.slice_triangles(it["tris"], z).tolist()
        cut = vm.slice_triangles(it["tris"], lidar_h)
        if not len(cut):
            continue
        per = float(np.hypot(cut[:, 2] - cut[:, 0], cut[:, 3] - cut[:, 1]).sum())
        if it["reflector"] or per < 1.2:
            continue
        faces += vm.oriented_faces(cut)
    grid = mb.free_space_grid(obst + keepout)

    def free_at(x, y):
        i, j = int((x - grid["lo"][0]) / grid["res"]), int((y - grid["lo"][1]) / grid["res"])
        return 0 <= i < grid["free"].shape[0] and 0 <= j < grid["free"].shape[1] and bool(grid["free"][i, j])
    kept = [f[:4] for f in faces
            if any(free_at((f[0] + f[2]) / 2 + f[4] * o, (f[1] + f[3]) / 2 + f[5] * o) for o in (0.35, 0.6, 1.0))]
    return np.array(mb.merge_collinear(kept, angle_tol_deg=1.5, gap_tol=0.02, min_len=0.05)), items


# ------------------------------------------------------------------ 비교

def compare(G, R):
    import map_eval as me
    Pg, _, wg = me.sample_segments(G, 0.05)
    dg = me.nearest_on_segments(Pg, R)[0] * 1000
    Pr, _, wr = me.sample_segments(R, 0.05)
    dr = me.nearest_on_segments(Pr, G)[0] * 1000
    T = me.icp_point_to_line(Pg, R, max_corr=0.3, w=wg)
    rec, pre = wr[dr <= 100].sum() / wr.sum(), wg[dg <= 100].sum() / wg.sum()
    return {"median_mm": float(np.median(dr)), "p95_mm": float(np.percentile(dr, 95)),
            "recall_10cm": float(rec), "precision_10cm": float(pre), "f1_10cm": float(2 * rec * pre / max(rec + pre, 1e-9)),
            "offset_dx_mm": float(1000 * T[0]), "offset_dy_mm": float(1000 * T[1]), "offset_dtheta_deg": math.degrees(T[2]),
            "segments": int(len(G)), "length_m": float(np.hypot(G[:, 2] - G[:, 0], G[:, 3] - G[:, 1]).sum())}


def part_labels(P, items, Mman):
    """기준 맵 샘플점 -> 부분 이름 (설비는 모델의 Equipment/<이름> 범위, 나머지는 외곽 4면)."""
    eq = {}
    for it in items:
        if "/Equipment/" in it["path"] and it["collider"]:
            k = it["path"].split("/Equipment/")[1].split("/")[0]
            Q = it["tris"].reshape(-1, 3)[:, :2]
            lo, hi = Q.min(0), Q.max(0)
            a = eq.get(k)
            eq[k] = (np.minimum(a[0], lo), np.maximum(a[1], hi)) if a else (lo, hi)
    lab = np.array(["?"] * len(P), dtype=object)
    for k, (lo, hi) in eq.items():
        m = (P[:, 0] > lo[0] - 0.3) & (P[:, 0] < hi[0] + 0.3) & (P[:, 1] > lo[1] - 0.3) & (P[:, 1] < hi[1] + 0.3)
        lab[m] = k
    L = np.hypot(Mman[:, 2] - Mman[:, 0], Mman[:, 3] - Mman[:, 1])
    ang = np.arctan2(Mman[:, 3] - Mman[:, 1], Mman[:, 2] - Mman[:, 0]) % (np.pi / 2)
    th = np.angle(np.sum(L * np.exp(4j * ang))) / 4
    c, s = math.cos(-th), math.sin(-th)
    U = P @ np.array([[c, -s], [s, c]]).T
    b = lab == "?"
    if b.any():
        umin, umax = np.percentile(U[b, 0], [1, 99])
        vmin, vmax = np.percentile(U[b, 1], [1, 99])
        dd = np.abs(np.c_[U[:, 1] - vmin, vmax - U[:, 1], U[:, 0] - umin, umax - U[:, 0]])
        names = np.array(["boundary south", "boundary north", "boundary west", "boundary east"])
        lab[b] = names[np.argmin(dd[b], 1)]
    order = ["boundary north", "boundary west", "boundary south", "boundary east"] + sorted(eq)
    return lab, [o for o in order if o in set(lab)]


def parts_table(maps, Mman, items):
    import map_eval as me
    P0, _, w0 = me.sample_segments(Mman, 0.05)
    lab, order = part_labels(P0, items, Mman)
    rows = []
    for name, G in maps.items():
        d = me.nearest_on_segments(P0, G)[0] * 1000
        for p in order:
            m = lab == p
            rows.append({"map": name, "part": p, "M0_length_m": round(float(w0[m].sum()), 1),
                         "median_mm": round(float(np.median(d[m]))), "p95_mm": round(float(np.percentile(d[m], 95))),
                         "max_mm": round(float(d[m].max())), "within_50mm_pct": round(100 * float(w0[m][d[m] <= 50].sum() / w0[m].sum()))})
    return rows, P0, lab, order


def parts_figure(path, name, G, P0, lab, order, rows):
    import map_eval as me
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.colors import Normalize
    d = me.nearest_on_segments(P0, G)[0] * 1000
    R = {r["part"]: r for r in rows if r["map"] == name}
    fig, ax = plt.subplots(figsize=(6, 6))
    for s in G:
        ax.plot([s[0], s[2]], [s[1], s[3]], "-", color="#bbbbbb", lw=0.8)
    sc = ax.scatter(P0[:, 0], P0[:, 1], c=np.clip(d, 0, 100), cmap="plasma", norm=Normalize(0, 100), s=3, lw=0)
    fig.colorbar(sc, ax=ax, shrink=0.6, extend="max").set_label("deviation of Mman from this map (mm)")
    for p in order:
        x, y = P0[lab == p].mean(0)
        ax.text(x, y, f"{p.replace('boundary ', '')}\n{R[p]['median_mm']} / {R[p]['p95_mm']}", fontsize=7, ha="center",
                bbox=dict(boxstyle="round,pad=0.15", fc="white", ec="#888888", lw=0.4, alpha=0.85))
    ax.set_title(f"{name} vs Mman - labels: median / p95 (mm)", fontsize=9)
    ax.set_aspect("equal")
    ax.grid(alpha=0.2)
    fig.tight_layout()
    fig.savefig(path, dpi=140)
    plt.close(fig)


# ------------------------------------------------------------------ 측위 시험

def frames_from_log(d, n):
    """npz 로그 -> [(기준 pose, 로봇 기준 점들)] (같은 pose 의 여러 스캐너는 합침)."""
    p = d["poses"][:n].astype(float)
    c = d["counts"][:n]
    cur = np.r_[0, np.cumsum(c)]
    pts = d["points"]
    sxy = d["sensor_xy"][:n] if "sensor_xy" in d else None
    off = d["lidar_offset"] if "lidar_offset" in d else np.zeros(2)
    out = {}
    for i in range(n):
        body = pts[cur[i]:cur[i + 1]].astype(float)
        if sxy is None:
            body = body + off
        out.setdefault(tuple(np.round(p[i], 5)), []).append(body)
    return [(np.array(k), np.concatenate(v)) for k, v in out.items()]


def localize(frames, maps, every, noise, seed=1):
    import map_eval as me
    rng = np.random.default_rng(seed)
    res = {k: [] for k in maps}
    for pose, body in frames[::every]:
        body = body[::3]
        if len(body) < 50:
            continue
        init = pose + np.r_[rng.normal(0, noise[0], 2), math.radians(rng.normal(0, noise[1]))]
        Pw = body @ me.rot(init[2]).T + init[:2]
        for k, M in maps.items():
            T = me.icp_point_to_line(Pw, M, max_corr=0.5, iters=40)
            pos = me.rot(T[2]) @ init[:2] + np.r_[T[0], T[1]]
            dth = (init[2] + T[2] - pose[2] + math.pi) % (2 * math.pi) - math.pi
            res[k].append((float(np.hypot(*(pos - pose[:2]))) * 100, abs(math.degrees(dth))))
    rows = []
    for k, v in res.items():
        a = np.array(v)
        if not len(a):
            continue
        rows.append({"map": k, "scans": len(a), "pos_median_cm": round(float(np.median(a[:, 0])), 2),
                     "pos_p95_cm": round(float(np.percentile(a[:, 0], 95)), 2), "pos_max_cm": round(float(a[:, 0].max()), 2),
                     "heading_p95_deg": round(float(np.percentile(a[:, 1], 95)), 3), "over_10cm": int((a[:, 0] > 10).sum())})
    return rows


def real_csv_to_npz(csv_path, npz_path):
    """실주행 스캔 CSV -> scan_log 형식 npz (점은 로봇 기준, 스캔마다 스캐너 원점)."""
    scans = {}
    with open(csv_path, encoding="utf-8-sig") as f:
        for r in csv.DictReader(f):
            rng = float(r["range"])
            if rng <= 0:
                continue
            key = r["scan_id"]
            s = scans.setdefault(key, {"pose": (float(r["pose_x"]), float(r["pose_y"]), float(r["pose_yaw"])),
                                       "sensor": (float(r["sensor_x"]), float(r["sensor_y"]), float(r["sensor_yaw"])), "pts": []})
            sx, sy, syaw = s["sensor"]
            a = float(r["angle"]) + syaw
            s["pts"].append((sx + rng * math.cos(a), sy + rng * math.sin(a)))
    keys = list(scans)
    np.savez(npz_path, poses=np.array([scans[k]["pose"] for k in keys], np.float32),
             counts=np.array([len(scans[k]["pts"]) for k in keys], np.int32),
             points=np.concatenate([np.array(scans[k]["pts"], np.float32) for k in keys]),
             sensor_xy=np.array([scans[k]["sensor"][:2] for k in keys], np.float32), lidar_offset=np.zeros(2, np.float32))
    return len(keys)


# ------------------------------------------------------------------ main

def write_csv(path, rows):
    if not rows:
        return
    with open(path, "w", newline="", encoding="utf-8-sig") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)


def main():
    import map_builder as mb
    C = CONFIG
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--run", default=C["run"])
    ap.add_argument("--logs", nargs="*", default=None, help="이름=경로 (기본: run 폴더의 scan_log*.npz)")
    ap.add_argument("--real-scans", default=None, help="실주행 스캔 CSV (형식은 위 설명)")
    ap.add_argument("--manual", default=C["manual"])
    ap.add_argument("--model", default=C["model"])
    ap.add_argument("--slice-height", type=float, default=None, help="Mslice 단면 높이 (기본: 로봇 USD 의 라이다 높이)")
    ap.add_argument("--all-scans", action="store_true", help="한 바퀴로 자르지 않고 로그 전체 사용")
    args = ap.parse_args()

    import map_eval as me
    import map2_converter as s2m
    mb._init_usd(headless=True)
    run = mb._resolve(args.run)
    out = os.path.join(run, "eval")
    os.makedirs(out, exist_ok=True)

    Mman = me.read_map2(mb._resolve(args.manual))
    lidar_h, robot_h = 0.25, 0.268
    rp_path = mb._resolve(C["robot"])
    if os.path.exists(rp_path):
        rstage = mb.Usd.Stage.Open(rp_path)
        rp = rstage.GetPrimAtPath(mb.CONFIG["robot_path"])
        for key, attr in (("lidar_h", "amr:lidarHeight"), ("robot_h", "amr:height")):
            a = rp.GetAttribute(attr) if rp and rp.IsValid() else None
            if a and a.IsValid() and a.Get() is not None:
                if key == "lidar_h":
                    lidar_h = float(a.Get())
                else:
                    robot_h = float(a.Get())
        del rp, rstage
    if args.slice_height:
        lidar_h = args.slice_height
    stage = mb.Usd.Stage.Open(mb._resolve(args.model))
    Mslice, items = slice_map(stage, lidar_h, robot_h)
    print(f"Mslice: 모델 {lidar_h:g} m 단면, 선분 {len(Mslice)}")

    rdir = os.path.join(run, "route") if os.path.isdir(os.path.join(run, "route")) else run
    route = os.path.join(rdir, os.path.basename(run) + "_route.json")
    nodes, loop_len = [], None
    if os.path.exists(route):
        R = json.load(open(route))
        nodes = [{"id": n["id"], "name": n["name"], "x": n["x"], "y": n["y"], "heading": n["heading_deg"], "links": n["links"]}
                 for n in R["nodes"]]
        loop_len = R.get("coverage", {}).get("loop_length_m")

    logs = {}
    if args.logs:
        for item in args.logs:
            k, v = item.split("=", 1)
            logs[k] = mb._resolve(v)
    else:
        for f in sorted(glob.glob(os.path.join(rdir, "scan_log*.npz"))):
            logs[os.path.splitext(os.path.basename(f))[0].replace("scan_log_", "").replace("scan_log", "latest")] = f

    maps, raw = {"Mslice": Mslice}, {}
    for name, path in logs.items():
        scans, d, n = load_log(path, not args.all_scans and C["one_loop"], loop_len)
        segs = build_map(scans)
        maps[name] = as_array(segs)
        raw[name] = (d, n)
        s2m.write_map2(os.path.join(out, name + ".map2"), segs, nodes, description="virtual scan " + name)
        print(f"{name}: 스캔 {len(scans)}, 선분 {len(segs)}")
    if args.real_scans:
        npz = os.path.join(out, "real_scans.npz")
        k = real_csv_to_npz(mb._resolve(args.real_scans), npz)
        scans, d, n = load_log(npz, False, None)
        segs = build_map(scans)
        maps["Mreal"] = as_array(segs)
        raw["Mreal"] = (d, n)
        s2m.write_map2(os.path.join(out, "Mreal.map2"), segs, nodes, description="real scans, same converter")
        print(f"Mreal: 실주행 스캔 {k}, 선분 {len(segs)}")

    summary = [{"map": k, "reference": "Mman", **{a: (round(b, 3) if isinstance(b, float) else b) for a, b in compare(G, Mman).items()}}
               for k, G in maps.items()]
    summary += [{"map": k, "reference": "Mslice (model)", **{a: (round(b, 3) if isinstance(b, float) else b) for a, b in compare(G, Mslice).items()}}
                for k, G in maps.items() if k != "Mslice"]
    if "Mreal" in maps:
        summary += [{"map": k, "reference": "Mreal (real scans)", **{a: (round(b, 3) if isinstance(b, float) else b) for a, b in compare(G, maps["Mreal"]).items()}}
                    for k, G in maps.items() if k != "Mreal"]
    write_csv(os.path.join(out, "summary.csv"), summary)

    rows, P0, lab, order = parts_table(maps, Mman, items)
    write_csv(os.path.join(out, "parts_mm.csv"), rows)
    for k, G in maps.items():
        parts_figure(os.path.join(out, f"parts_{k}.png"), k, G, P0, lab, order, rows)

    loc_rows = []
    targets = {"Mman": Mman, **maps}
    for name, (d, n) in raw.items():
        frames = frames_from_log(d, n)
        for r in localize(frames, targets, C["loc_every"], C["loc_noise"]):
            loc_rows.append({"scans_from": name, **r})
    write_csv(os.path.join(out, "localization.csv"), loc_rows)

    print("\n전체 (Mman 기준)")
    for r in summary:
        if r["reference"] == "Mman":
            print(f"  {r['map']:<12} 중앙값 {r['median_mm']:6.0f} mm  p95 {r['p95_mm']:6.0f} mm  F1 {r['f1_10cm']:.3f}  "
                  f"오프셋 ({r['offset_dx_mm']:.0f}, {r['offset_dy_mm']:.0f}) mm {r['offset_dtheta_deg']:.3f}°")
    print(f"\n결과: {os.path.relpath(out, HERE)}  (summary.csv, parts_mm.csv, localization.csv, *.map2, parts_*.png)")


if __name__ == "__main__":
    main()
