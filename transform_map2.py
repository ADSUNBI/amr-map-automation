#!/usr/bin/env python3
"""map2 좌표 변환: 가상 AMR 초기 pose -> 실제 AMR 초기 pose 기준으로 map2 전체를 옮긴다.

변환식 (2D 강체 변환, 회전 후 이동)
    dθ = θ_real - θ_sim
    p' = R(dθ) · p + t,   t = p_real - R(dθ) · p_sim

변환 대상
    Localization.Points   pos=x y
    Localization.Segments p1=x y  p2=x y
    Localization.Circles  pos=x y r      (반지름 r 은 유지)
    Navigation.Nodes      pose=x y θ     (θ 에 dθ 를 더함, rad. 원래 값이 음수면 -π~π, 아니면 0~2π)
공분산(cov) 값은 그대로 둔다. x, y 분산이 서로 다르면 경고만 출력한다.

사용법 (상대 경로는 이 파일이 있는 map/ 폴더 기준)
    # 기준맵 + 실제 AMR 초기 pose -> output/tr/<AMR 모델>/amr_<n>.map2
    python transform_map2.py output/tr/tr_standard.map2 --pose 1.2 3.4 90

    --amr      AMR 모델 이름 (기본: sites/<현장>/site.json 의 첫 AMR). 출력 폴더 이름이 됨
    --num      호기 번호 n (기본: 그 폴더에서 아직 안 쓴 가장 작은 번호)
    --pose     실제 초기 pose x y θ(도). 없으면 site.json 의 amrs.<모델>.start_poses.<n>,
               그것도 없으면 터미널에서 묻고 site.json 에 저장
    --sim      가상 초기 pose x y θ(도) (기본: site.json sim_pose, 없으면 기준맵 Home 노드)
    -o         출력 경로 직접 지정
    <현장> 은 기준맵이 있는 폴더 이름 (output/tr/tr_standard.map2 -> tr)

    # 다른 코드에서
    from transform_map2 import transform_map2
    transform_map2("tr_standard.map2", real_pose=(1.2, 3.4, math.radians(90)), out_path="amr_1.map2")
"""
import argparse
import json
import math
import os
import re
import sys

NUM = r'(-?\d+(?:\.\d+)?(?:[eE][-+]?\d+)?)'
TWO_PI = 2.0 * math.pi


# --------------------------------------------------------------------------- 수학
def make_transform(sim_pose, real_pose):
    """(x, y, θ[rad]) 두 개로 변환 함수와 (dx, dy, dθ)를 만든다."""
    xs, ys, ths = sim_pose
    xr, yr, thr = real_pose
    dth = (thr - ths + math.pi) % TWO_PI - math.pi      # (-π, π]
    c, s = math.cos(dth), math.sin(dth)
    tx = xr - (c * xs - s * ys)
    ty = yr - (s * xs + c * ys)

    def tf_xy(x, y):
        return c * x - s * y + tx, s * x + c * y + ty

    def tf_pose(x, y, th):
        x2, y2 = tf_xy(x, y)
        th2 = th + dth                      # keep the source convention:
        if th < 0:                          #   negative input -> (-π, π]
            return x2, y2, (th2 + math.pi) % TWO_PI - math.pi
        return x2, y2, th2 % TWO_PI         #   otherwise      -> [0, 2π)

    return tf_xy, tf_pose, (tx, ty, dth)


# --------------------------------------------------------------------------- map2 파싱
def read_home_pose(text):
    """Navigation.Nodes 의 'Home node=N' 노드 pose (x, y, θ[rad]) 를 돌려준다. 없으면 None."""
    m = re.search(r'Home\s+node=(\d+)', text)
    if not m:
        return None
    n = re.search(rf'Node id={m.group(1)}\b[^~\n]*?pose={NUM} {NUM} {NUM}', text)
    return tuple(float(v) for v in n.groups()) if n else None


def _fmt(v, ref=None):
    """map2_converter.num() 과 같은 형식: 유효숫자 6자리, 뒤의 0 제거."""
    return '{0:g}'.format(round(float(v), 6))


def transform_map2_text(text, sim_pose, real_pose):
    """map2 문자열을 변환해 (새 문자열, 통계 dict) 를 돌려준다."""
    tf_xy, tf_pose, T = make_transform(sim_pose, real_pose)
    stats = {'points': 0, 'segments': 0, 'circles': 0, 'nodes': 0, 'anisotropic_cov': 0}

    def sub_xy(m):
        x, y = tf_xy(float(m.group(2)), float(m.group(3)))
        return f'{m.group(1)}{_fmt(x, m.group(2))} {_fmt(y, m.group(3))}'

    out = []
    for line in text.splitlines(keepends=True):
        s = line.lstrip()
        if s.startswith('Point id='):
            line = re.sub(rf'(pos=){NUM} {NUM}', sub_xy, line, count=1)
            stats['points'] += 1
        elif s.startswith('Segment id='):
            line = re.sub(rf'(p1=){NUM} {NUM}', sub_xy, line, count=1)
            line = re.sub(rf'(p2=){NUM} {NUM}', sub_xy, line, count=1)
            stats['segments'] += 1
        elif s.startswith('Circle id='):
            line = re.sub(rf'(pos=){NUM} {NUM}', sub_xy, line, count=1)   # 세 번째 값(반지름)은 그대로
            stats['circles'] += 1
        elif s.startswith('Node id='):
            def sub_pose(m):
                x, y, th = tf_pose(float(m.group(2)), float(m.group(3)), float(m.group(4)))
                return f'{m.group(1)}{_fmt(x, m.group(2))} {_fmt(y, m.group(3))} {_fmt(th, m.group(4))}'
            line = re.sub(rf'(pose=){NUM} {NUM} {NUM}', sub_pose, line, count=1)
            stats['nodes'] += 1
        # x, y 분산이 다른 공분산은 회전 시 바뀌어야 하므로 알려만 준다
        for cm in re.finditer(rf'cov\d?={NUM} {NUM}', line) if s.startswith(('Point', 'Segment')) else ():
            if not math.isclose(float(cm.group(1)), float(cm.group(2)), rel_tol=1e-3):
                stats['anisotropic_cov'] += 1
        out.append(line)
    return ''.join(out), stats, T


# --------------------------------------------------------------------------- 파일 단위
def transform_map2(in_path, real_pose, sim_pose=None, out_path=None, verbose=True):
    """map2 파일을 변환해 저장하고 출력 경로를 돌려준다.

    real_pose : 실제 AMR 초기 pose (x[m], y[m], θ[rad])
    sim_pose  : 가상 환경 AMR 초기 pose. None 이면 map2 의 Home 노드 pose 사용
    out_path  : None 이면 '<입력 이름>_aligned.map2'
    """
    text = open(in_path, encoding='utf8').read()
    if sim_pose is None:
        sim_pose = read_home_pose(text)
        if sim_pose is None:
            raise ValueError('map2 에 Home 노드가 없습니다. sim_pose 를 직접 지정하세요.')
    new, st, (tx, ty, dth) = transform_map2_text(text, sim_pose, real_pose)
    if out_path is None:
        root, ext = os.path.splitext(in_path)
        out_path = f'{root}_aligned{ext or ".map2"}'
    if os.path.abspath(out_path) == os.path.abspath(in_path):
        raise ValueError('원본 파일을 덮어쓰지 않습니다. 다른 출력 경로를 지정하세요.')
    with open(out_path, 'w', encoding='utf8', newline='') as f:
        f.write(new)

    if verbose:
        print(f'변환: 회전 {math.degrees(dth):+.3f}°, 이동 ({tx:+.4f}, {ty:+.4f}) m')
        print(f"  Points {st['points']}, Segments {st['segments']}, Circles {st['circles']}, Nodes {st['nodes']}")
        if st['anisotropic_cov']:
            print(f"  주의: x/y 분산이 다른 공분산 {st['anisotropic_cov']}개는 회전하지 않고 그대로 두었습니다.")
        home = read_home_pose(new)
        if home is not None:
            ex = math.hypot(home[0] - real_pose[0], home[1] - real_pose[1])
            eth = math.degrees((home[2] - real_pose[2] + math.pi) % TWO_PI - math.pi)
            print(f'  검증: Home 노드 -> ({home[0]:.4f}, {home[1]:.4f}, {math.degrees(home[2]):.2f}°)'
                  f'  위치 오차 {ex * 1000:.2f} mm, 각도 오차 {eth:.4f}°')
        print(f'저장: {out_path}')
    return out_path


# --------------------------------------------------------------------------- CLI
def _ask_pose(prompt, default=None):
    while True:
        hint = '' if default is None else f' [Enter = {default[0]:.4f} {default[1]:.4f} {math.degrees(default[2]):.2f}]'
        s = input(f'{prompt} x[m] y[m] θ[deg]{hint}: ').strip()
        if not s and default is not None:
            return default
        try:
            x, y, th = (float(v) for v in s.replace(',', ' ').split())
            return x, y, math.radians(th)
        except ValueError:
            print('  숫자 3개를 입력하세요. 예: 1.2 3.4 90')


HERE = os.path.dirname(os.path.abspath(__file__))


def _resolve(path):
    """절대 경로나 현재 폴더에 있는 경로는 그대로, 아니면 map/ 폴더 기준."""
    if os.path.isabs(path) or os.path.exists(path):
        return os.path.abspath(path)
    return os.path.join(HERE, path)


def _load_site(map_path):
    """기준맵 폴더 이름으로 sites/<현장>/site.json 을 찾는다. (경로, 내용) - 없으면 (경로, {})."""
    site = os.path.basename(os.path.dirname(os.path.abspath(map_path)))
    path = os.path.join(HERE, 'sites', site, 'site.json')
    if os.path.exists(path):
        with open(path, encoding='utf8') as f:
            return path, json.load(f)
    return path, {}


def _next_num(folder):
    used = set()
    if os.path.isdir(folder):
        for f in os.listdir(folder):
            m = re.fullmatch(r'amr_(\d+)\.map2', f)
            if m:
                used.add(int(m.group(1)))
    n = 1
    while n in used:
        n += 1
    return n


def main():
    ap = argparse.ArgumentParser(description='기준맵 + 실제 AMR 초기 pose -> AMR 배포용 map2')
    ap.add_argument('map2', help='기준맵 (예: output/tr/tr_standard.map2)')
    ap.add_argument('--pose', '--real', dest='pose', type=float, nargs=3, metavar=('X', 'Y', 'TH'),
                    help='실제 AMR 초기 pose (θ: 도)')
    ap.add_argument('--amr', help='AMR 모델 이름 (기본: site.json 의 첫 AMR)')
    ap.add_argument('--num', type=int, help='호기 번호 n -> amr_<n>.map2 (기본: 다음 빈 번호)')
    ap.add_argument('--sim', type=float, nargs=3, metavar=('X', 'Y', 'TH'),
                    help='가상 AMR 초기 pose (θ: 도, 기본: site.json sim_pose, 없으면 Home 노드)')
    ap.add_argument('-o', '--out', help='출력 map2 (기본: <현장 폴더>/<AMR 모델>/amr_<n>.map2)')
    ap.add_argument('--rad', action='store_true', help='θ 를 라디안으로 입력')
    a = ap.parse_args()

    conv = (lambda v: v) if a.rad else math.radians
    src = _resolve(a.map2)
    if not os.path.exists(src):
        sys.exit('기준맵이 없습니다: ' + src)
    site_dir = os.path.dirname(os.path.abspath(src))
    site_json, site = _load_site(src)
    amr = a.amr or next(iter(site.get('amrs', {})), 'amr')
    entry = site.setdefault('amrs', {}).setdefault(amr, {})
    out_dir = os.path.join(site_dir, amr)
    num = a.num if a.num is not None else _next_num(out_dir)
    poses = entry.setdefault('start_poses', {})
    text = open(src, encoding='utf8').read()

    if a.sim:
        sim = (a.sim[0], a.sim[1], conv(a.sim[2]))
    elif entry.get('sim_pose'):
        sp = entry['sim_pose']; sim = (sp[0], sp[1], math.radians(sp[2]))
    else:
        sim = read_home_pose(text)
    if sim is None:
        sys.exit('기준맵에 Home 노드가 없습니다. --sim 으로 가상 pose 를 지정하세요.')

    if a.pose:
        real = (a.pose[0], a.pose[1], conv(a.pose[2]))
    elif poses.get(str(num)):
        rp = poses[str(num)]; real = (rp[0], rp[1], math.radians(rp[2]))
        print(f'[{amr} #{num}] site.json 의 실제 초기 pose 사용: {rp}')
    else:
        print(f'[{amr} #{num}] 가상 초기 pose: x {sim[0]:.4f}  y {sim[1]:.4f}  θ {math.degrees(sim[2]):.2f}°')
        real = _ask_pose(f'[{amr} #{num}] 실제 AMR 초기 pose')
        if os.path.exists(site_json):
            poses[str(num)] = [round(real[0], 4), round(real[1], 4), round(math.degrees(real[2]), 3)]
            entry.pop('start_pose', None)
            with open(site_json, 'w', encoding='utf8') as f:
                json.dump(site, f, indent=2, ensure_ascii=False); f.write('\n')
            print('site.json 에 저장: ' + os.path.relpath(site_json, HERE))

    out = _resolve(a.out) if a.out else os.path.join(out_dir, f'amr_{num}.map2')
    os.makedirs(os.path.dirname(out), exist_ok=True)
    print('입력: ' + src)
    transform_map2(src, real, sim, out)


if __name__ == '__main__':
    main()
