"""V2: 도면(위에서 본 바닥 윤곽) 맵 M_draw 와 높이별 가상 주행 맵 비교 + 측위."""
import sys, json, math, numpy as np
import os; sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__)))); sys.path.insert(0, os.path.dirname(os.path.abspath(__file__))); sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'core'))   # map/ 에서 실행
import map_builder as mb; mb._init_usd(headless=True)
import virtual_driving as vm, evaluate_maps as ev, map_eval as me
from scipy.spatial import ConvexHull
st = mb.Usd.Stage.Open('sites/tr/tr_flat.usdc')
items, keepout = vm.collect_geometry(st)
groups = {}
for it in items:
    if not it['collider']:
        continue
    g = '/'.join(it['path'].split('/')[:4])
    groups.setdefault(g, []).append(it['tris'].reshape(-1, 3)[:, :2])
faces, obst = [], []
for g, P in groups.items():
    P = np.concatenate(P)
    H = P[ConvexHull(P).vertices]
    segs = np.c_[H, np.roll(H, -1, 0)]
    obst += segs.tolist()
    if '/Cones/' not in g:                                 # 콘은 장애물로만 (도면 선·반사판과 별개)
        faces += vm.oriented_faces(segs)
R0 = json.load(open('output_h/tr/tr_route.json'))['nodes'][0]
grid = mb.free_space_grid(obst + keepout, seeds=[(R0['x'], R0['y'])])
def free_at(x, y):
    i, j = int((x - grid['lo'][0]) / grid['res']), int((y - grid['lo'][1]) / grid['res'])
    return 0 <= i < grid['free'].shape[0] and 0 <= j < grid['free'].shape[1] and bool(grid['free'][i, j])
kept = [f[:4] for f in faces if any(free_at((f[0]+f[2])/2 + f[4]*o, (f[1]+f[3])/2 + f[5]*o) for o in (0.35, 0.6, 1.0))]
print("faces", len(faces), "kept", len(kept), "free", grid["free"].sum(), grid.get("leaked")); D = np.array(mb.merge_collinear(kept, angle_tol_deg=1.5, gap_tol=0.02, min_len=0.05)); print(D.shape)
np.save('M_draw.npy', D)
LD = float(np.hypot(D[:,2]-D[:,0], D[:,3]-D[:,1]).sum())
print('M_draw segments', len(D), 'length', round(LD, 1))
route = json.load(open('output_h/tr/tr_route.json')); loop = route['coverage']['loop_length_m']
PD, _, wD = me.sample_segments(D, 0.05)
out = {'draw_len': LD, 'rows': []}
for k in ('h010', 'h025', 'h075', 'h090'):
    G = np.asarray(me.read_map2(f'output_h/tr/eval/{k}.map2'), float)[:, :4]
    PG, _, wG = me.sample_segments(G, 0.05)
    dD = me.nearest_on_segments(PD, G)[0]; dG = me.nearest_on_segments(PG, D)[0]
    seen = float(wD[dD <= 0.10].sum() / wD.sum())          # 도면 선 중 이 높이에서 실제로 보이는 비율
    inD = float(wG[dG <= 0.10].sum() / wG.sum())           # 이 높이에서 보이는 면 중 도면에 있는 비율
    scans, d, n = ev.load_log(f'/mnt/user-data/uploads/map/output/tr/scan_log_{k}.npz', True, loop)
    frames = ev.frames_from_log(d, n)
    L = {r['map']: r for r in ev.localize(frames, {'draw': D, 'own': G}, 6, (0.10, 2.0))}
    row = {'map': k, 'virt_len': round(float(np.hypot(G[:,2]-G[:,0], G[:,3]-G[:,1]).sum()), 1),
           'draw_seen_frac': round(seen, 3), 'unseen_draw_m': round(LD * (1 - seen), 1), 'virt_in_draw_frac': round(inD, 3),
           'loc_own': L['own'], 'loc_draw': L['draw']}
    out['rows'].append(row); print(json.dumps(row))
json.dump(out, open('drawing_result.json', 'w'), indent=1)
