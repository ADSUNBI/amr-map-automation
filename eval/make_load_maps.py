"""AMR 에 넣어 볼 map2 만들기 (맵 로드 시험용).

생성 맵의 Localization.Segments 만 쓰고, 나머지(반사판 Circles, Points, 주행 노드·홈)는
지금 쓰는 수동 맵 그대로 둔다. 그래서 로봇이 평소 홈에서 출발하고 평소 노드로 다니며,
바뀌는 것은 위치 추정에 쓰는 선분뿐이다.

  python experiments/make_load_maps.py                  # 기본 입력/출력
출력 (output/tr/load_test/)
  TR_Mvirt_load.map2      가상 주행 맵(Mvirt) 선분, 공분산은 수동 맵과 같은 값(5.625e-3)
  TR_Mvirt_load_cov.map2  가상 주행 맵 선분, 관측 기반 공분산
  TR_Mslice_load.map2        모델 단면 맵(Mslice) 선분, 공분산 5.625e-3
"""
import os
import re
import sys

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))   # map/ (이 파일은 map/eval/ 에 있음)
MANUAL = os.path.join(HERE, "TR_output_1021_new.map2")
MVIRT = os.path.join(HERE, "output", "tr", "tr_Mvirt.map2")
MSLICE = os.path.join(HERE, "output", "tr", "tr_Mslice.map2")
OUT = os.path.join(HERE, "output", "tr", "load_test")
UNIFORM = "5.625e-03 5.625e-03 1.000e-06"


def bins(text):
    """map2 -> (header lines, {bin name: [body lines]}, bin order)."""
    head, out, order, cur = [], {}, [], None
    for line in text.splitlines():
        if line.startswith("Bin "):
            cur = line[4:].strip(); out[cur] = []; order.append(cur)
        elif line.strip() == "~" and cur is not None:
            cur = None
        elif cur is None:
            head.append(line)
        else:
            out[cur].append(line)
    return head, out, order


def segments(path, uniform):
    _, b, _ = bins(open(path, encoding="utf-8").read())
    segs = []
    for line in b.get("Localization.Segments", []):
        m = re.search(r"p1=(\S+) (\S+) p2=(\S+) (\S+) cov1=(\S+ \S+ \S+) cov2=(\S+ \S+ \S+)", line)
        if m:
            x1, y1, x2, y2, c1, c2 = m.groups()
            segs.append((x1, y1, x2, y2, UNIFORM if uniform else c1, UNIFORM if uniform else c2))
    return segs


def write(path, desc, map_id, segs, manual):
    _, b, _ = bins(manual)
    pts = [l for l in b.get("Localization.Points", []) if l.strip()]
    cir = [l for l in b.get("Localization.Circles", []) if l.strip()]
    nodes = b.get("Navigation.Nodes", [])
    L = [f'Description "{desc}" ~', f"Id {map_id} ~", "Level 1 ~", "Version 1 ~"]
    nid = 1
    L.append("Bin Localization.Points")
    for l in pts:
        L.append(re.sub(r"id=\d+", f"id={nid}", l, count=1)); nid += 1
    L.append("~")
    L.append("Bin Localization.Segments")
    for x1, y1, x2, y2, c1, c2 in segs:
        L.append(f"    Segment id={nid} p1={x1} {y1} p2={x2} {y2} cov1={c1} cov2={c2} ~"); nid += 1
    L.append("~")
    L.append("Bin Localization.Circles")
    for l in cir:
        L.append(re.sub(r"id=\d+", f"id={nid}", l, count=1)); nid += 1
    L.append("~")
    L.append("Bin Navigation.Nodes")
    L += nodes
    L.append("~")
    with open(path, "w", encoding="utf-8", newline="\n") as f:
        f.write("\n".join(L) + "\n")
    return len(pts), len(segs), len(cir)


def main():
    manual = open(MANUAL, encoding="utf-8").read()
    os.makedirs(OUT, exist_ok=True)
    jobs = [("TR_Mvirt_load.map2", "virtual scan Mvirt (Isaac Sim, 2 LiDAR 0.25 m), manual reflectors+nodes", 36011, MVIRT, True),
            ("TR_Mvirt_load_cov.map2", "virtual scan Mvirt, observation-based covariance, manual reflectors+nodes", 36012, MVIRT, False),
            ("TR_Mslice_load.map2", "model slice Mslice 0.25 m, manual reflectors+nodes", 36013, MSLICE, True)]
    for name, desc, mid, src, uni in jobs:
        n = write(os.path.join(OUT, name), desc, mid, segments(src, uni), manual)
        print(f"{name}: points {n[0]}, segments {n[1]}, circles {n[2]}")


if __name__ == "__main__":
    main()
