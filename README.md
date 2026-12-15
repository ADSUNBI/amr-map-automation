# AMR 맵 자동 생성 (현장 3D 모델 → Isaac Sim 가상 주행 → AMR 맵)

현장 3D 모델(USD)에서 맵핑 경로를 계산하고, 가상 AMR이 그 경로를 한 바퀴 돌며 LiDAR로 스캔해 AMR에 임포트할 맵(map2)을 만듭니다. 현장에서 직접 맵핑하지 않아도 됩니다.

```
sites/tr/tr.usda ──virtual_driving.py──▶ 단면(로봇 높이·LiDAR 높이) → 맵핑 경로
  (현장 3D 모델)      + robots/tr_amr/tr_amr.usd ──▶ output/tr/route/tr_scene.usd (로봇 + 모델 + 경로)
                                            ──Isaac Sim 주행·스캔──▶ output/tr/route/scan_log.npz
                                                                          │
                output/tr/tr_standard.map2 ◀──map2_converter.py─────────────┘
                (기준맵)  │
                          ├──transform_map2.py --pose x y θ──▶ output/tr/tr_amr/amr_1.map2
                          │     (sites/tr/site.json 의 실제 초기 pose 로 좌표 변환 = 배포용)
                          └──eval/map_eval.py──▶ 실제 맵과 비교 (논문 검증)
```

## 받기와 업데이트 (Git)

저장소: <https://github.com/TR-Proj/amr-map-automation>

```powershell
# 처음 한 번: 받기
cd {PROJECT Dir}
git clone https://github.com/TR-Proj/amr-map-automation.git

# 이후: 최신 내용 받기 (받은 폴더에서)
cd {PROJECT Dir}\amr-map-automation
git status        # 고친 파일이 있는지 먼저 확인
git pull
```

- `git status`에 고친 파일(`modified:`)이 있으면, 올릴 내용이면 먼저 `git add` → `git commit` 하고, 필요 없으면 `git restore <파일>`로 되돌린 뒤 `git pull` 하세요.
- 고친 내용을 올릴 때: `git add <파일>` → `git commit -m "무엇을 바꿨는지"` → `git pull`(다른 사람이 먼저 올린 것 받기) → `git push`.
- `output/`, `archive/`는 Git에 포함되지 않으므로 pull로 덮어써지지 않습니다.

## 빠른 시작 (TR 현장)

```powershell
cd C:\IsaacSim                                   # Isaac Sim 설치 폴더
$map = "{PROJECT Dir}\amr-map-automation"       # 이 저장소 폴더 (예: C:\Users\namsj\Desktop\isaacsim_project\map)
.\python.bat $map\robots\build_robot.py        # 로봇 사양(robot.json)을 바꿨을 때만
.\python.bat $map\virtual_driving.py            # 경로 계산 + Isaac Sim 실행 (한 바퀴 주행)
# Isaac Sim 창을 닫으면 기준맵 output\tr\tr_standard.map2 가 자동으로 만들어짐
.\python.bat $map\transform_map2.py output\tr\tr_standard.map2 --pose 1.2 3.4 90   # AMR 배포용: output\tr\tr_amr\amr_1.map2
```

다른 로봇·현장: `virtual_driving.py --robot robots/special_amr/special_amr.usd --model sites/xx/xx.usda`.
상대 경로는 모두 이 폴더(`map`) 기준입니다. 현장 모델을 Isaac Sim에서 고친 뒤에는 `virtual_driving.py`만 다시 실행하면 경로가 새 모델에 맞춰집니다.

## 폴더 구조

```
map/
├─ virtual_driving.py     현장 모델 → 맵핑 경로 → 로봇 합치기 → Isaac Sim 주행 (메인)
├─ transform_map2.py      기준맵 + 실제 AMR 초기 pose → AMR 배포용 map2
├─ core/                  공용 코드 (직접 실행하지 않음)
│  ├─ map_builder.py      경로 계산, 로봇 장면 합치기, Isaac Sim 실행
│  └─ map2_converter.py   스캔 로그 → 기준맵(map2). virtual_driving.py 가 주행 후 자동 실행 (다시 만들 때만 직접 실행)
├─ robots/                로봇 모델
│  ├─ mobile.usd          템플릿 (상자 차체 + 바퀴 4개 + LiDAR + 주행·스캔 그래프)
│  ├─ build_robot.py      robot.json → 로봇 USD (AMR Tools 의 Rebuild robot USD 도 이것을 씀)
│  ├─ scripts/            로봇 그래프가 실행하는 스크립트 (주행 / 궤적 기록 / LiDAR 스캔 기록)
│  ├─ tr_amr/             TR 현장 AMR: robot.json → tr_amr.usd (virtual_driving.py 기본 로봇)
│  └─ special_amr/        특수물류용 AMR: robot.json + amr.urdf(+ meshes/) → STEP 겉모양을 씌운 로봇
├─ sites/                 현장별 입력
│  └─ tr/
│     ├─ tr.usda          TR 현장 3D 모델 = 입력 (기준 파일). 경계 패널 40, 반사띠 고깔 32, 설비 E1~E6 자리
│     └─ site.json        AMR별 실제 초기 pose (AMR 배포용 map2 좌표 변환에 사용)
├─ exts/amr.tools/        Isaac Sim 확장 (AMR Tools 창: map2 내보내기, 주행 파라미터, 로봇 치수)
├─ output/tr/             실행 결과 (Git 제외, 3절 표)
│  ├─ tr_standard.map2    기준맵 (map2_converter.py)
│  ├─ route/              장면, 경로, 스캔 로그
│  ├─ <AMR 모델>/         배포용 map2: amr_1.map2, amr_2.map2 … (transform_map2.py)
│  └─ eval/               검증 결과 (evaluate_maps.py)
├─ TR_output_1021_new.map2  TR 현장 수동 맵핑 지도 (검증 기준, Git 제외)
├─ eval/                  논문 검증 (6절)
│  ├─ map_eval.py         AMR 맵 두 개 비교 (map2_converter.py --reference 도 이것을 씀)
│  ├─ evaluate_maps.py    가상 맵 평가 (트윈 대비 정확도, 높이별 맵, 측위)
│  ├─ drawing_map.py      도면(바닥 윤곽) 맵 비교 (1회성 실험, 저장소에 없는 파일 필요)
│  └─ make_load_maps.py   임포트 시험용 맵
└─ archive/               지금은 안 쓰지만 보관하는 것 (git 에서 제외)
   ├─ legacy/             예전 DXF 방식 스크립트·결과, 고치기 전 백업 (backup_original/)
   ├─ sites/tr/source/    tr.usda 를 처음 만든 스크립트와 자료 (build_tr_model.py, tr_layout.json, map.dxf)
   ├─ tools/              Script Editor 1회용 도구 (fit_equipment, fit_conveyor, probe_rtx)
   ├─ robots/             실험용 로봇 (tr_amr_3d: 3D LiDAR, tr_amr_ms3: RTX microScan3)
   └─ output/tr/          높이별·센서별 비교 실험 로그 (scan_log_h010/h075/h090/3d/ms3)
```

### Git에 없는 파일

| 경로 | 내용 | 없을 때 |
| --- | --- | --- |
| `output/` | 실행 결과 | `virtual_driving.py`를 실행하면 생김 |
| `archive/` | 예전 스크립트·결과, 실험 로그 | 일반 사용에는 필요 없음 |
| `TR_output_1021_new.map2` | 실제 AMR로 만든 TR 현장 수동 맵 (현장 데이터) | 6절 검증에만 필요. 담당자에게 받아 이 폴더에 두거나 `--manual`로 경로 지정 |

## 요구 사항

- NVIDIA Isaac Sim 4.5 (Windows에서 확인). 스크립트는 모두 Isaac Sim 내장 Python(`python.bat`)으로 실행합니다.
- numpy, scipy, matplotlib, pxr(USD)는 Isaac Sim에 들어 있어 따로 설치할 필요가 없습니다.
- `requirements.txt`의 `ezdxf`는 보관된 DXF 방식(`archive/legacy/dxf_to_usd.py`)에만 필요합니다.

```powershell
cd C:\IsaacSim
.\python.bat -m pip install -r {PROJECT Dir}\amr-map-automation\requirements.txt   # DXF 방식을 쓸 때만
```

## 1. 현장 3D 모델: `sites/tr/tr.usda`

이 파일 하나가 **기준**입니다. Isaac Sim에서 열어 직접 고치고 저장하면 됩니다.

- 설비는 `/Environment/Equipment/E1`~`E6` 아래에 실측 치수로 만드세요. E1~E6 Xform은 자리 중심에 긴 변 방향으로 놓여 있고, 바닥 크기가 메모(doc)로 적혀 있습니다.
- **LiDAR와 로봇은 충돌체(collider)만 봅니다.** 만든 물체에 Add → Physics → Collider를 붙이세요. 빠뜨리면 `virtual_driving.py`가 "collider 없는 도형"으로 알려줍니다.
- 패널·고깔도 직접 옮기거나 지워도 됩니다. 자동으로 다시 만들어지지 않습니다(`archive/sites/tr/source/build_tr_model.py --force`를 직접 실행할 때만 처음 상태로 돌아감).
- 바닥의 파란 점선(설비 자리)은 화면에만 보이고 LiDAR에는 안 보입니다. 경로 계산 때는 로봇이 들어가지 않는 구역으로 씁니다.

## 2. 로봇 사양: `robots/tr_amr/robot.json`

가상 AMR의 치수와 센서를 실제 AMR에 맞추는 파일입니다. 값을 바꾼 뒤 `.\python.bat $map\robots\build_robot.py`를 실행하면 `tr_amr.usd`가 다시 만들어집니다.

Isaac Sim 안에서는 **AMR Tools 창 → AMR Geometry & Sensor**에서 같은 값을 고칠 수 있습니다.
- `Apply to open scene`: 열린 장면의 로봇에 바로 적용 (시뮬레이션을 멈춘 상태에서). 저장은 안 됨
- `Save robot.json`: 입력한 값을 사양 파일에 저장
- `Rebuild robot USD`: 저장 후 `tr_amr.usd`를 다시 만듦. 크기나 LiDAR 높이를 바꿨으면 `virtual_driving.py`를 다시 실행해야 경로와 단면 높이에 반영됨. 바퀴·센서의 물리 관절 기준점도 새 치수에 맞춰 다시 계산하므로, 크기는 USD에서 손으로 고치지 말고 이 파일로 바꾸세요.

| 항목 | 값 | 출처 |
| --- | --- | --- |
| `body` 길이·폭·높이 | 1.2 × 0.9 × 0.268 m, 바닥 간격 0.04 m | 사양표 (바닥 간격은 가정) |
| `wheels` | 반지름 0.10 m, 폭 0.06 m, 앞뒤 간격 0.70 m | **확인 필요**. 바퀴 4개 차동 조향으로 근사 (제자리 회전 가능) |
| `lidar` | 앞면 중앙 x 0.62 m, 높이 0.25 m, 수평 270°, 0.25° 간격, 0.05~30 m, 한 평면 | 위치·높이: 현장 확인 (2026-10-27). 시야·간격·거리: **확인 필요** (안전 레이저 스캐너 기준 가정) |
| `lidar2` | 뒷면 중앙 x −0.62 m, 뒤쪽 방향(180°). 높이·시야·거리는 `lidar`와 같음. `enabled` 0이면 끔 | 현장 확인 (앞뒤 중앙 각 1개) |
| `drive` | 최고 속도 1.0 m/s, 가속 0.5 m/s², 회전 0.8 rad/s, 장애물 정지 0.8 m | **확인 필요** |

이 값들은 로봇 USD에 기록되고, 두 곳에서 그대로 씁니다.
- 주행 스크립트: 바퀴 반지름·좌우 간격·속도(`amr:param:*`)를 시작할 때 읽습니다. AMR Tools의 AMR Params 슬라이더로 속도 등을 바꾸면 그 값이 우선합니다.
- `virtual_driving.py`: LiDAR 높이(단면 높이), 몸체 높이, 경로 계산 반경(차체 대각선 절반 + 5 cm)을 읽습니다.

LiDAR 스캔 스크립트는 로봇 prim의 `amr:lidarPaths`에 적힌 LiDAR(앞·뒤)를 모두 읽고, 로봇 차체에 맞은 점(자기 몸)과 반사가 없는 빔(최대 거리)을 빼고 기록합니다. `scan_log.npz`에는 점이 로봇 기준 좌표로, 스캔마다 어느 LiDAR에서 왔는지(`sensor_xy`)가 함께 저장됩니다. 예전 한 대짜리 로그도 `map2_converter.py`가 그대로 읽습니다.

## 3. 가상 주행·스캔: `virtual_driving.py`

```powershell
.\python.bat $map\virtual_driving.py                                # sites/tr/tr.usda
.\python.bat $map\virtual_driving.py --model sites/xx/xx.usda       # 다른 현장
.\python.bat $map\virtual_driving.py --no-launch                    # 파일만 만들고 Isaac Sim 은 안 띄움
.\python.bat $map\virtual_driving.py --scan-height 0.75             # 경로는 그대로, LiDAR 만 0.75 m 로 올려 주행 (로그: scan_log_h075.npz)
```

Isaac Sim 창을 닫으면 `core/map2_converter.py`가 바로 실행되어 기준맵 `output/<현장>/<현장>_standard.map2`를 만듭니다(`--no-convert`로 끔).

주요 옵션: `--model`(현장 모델), `--robot`(로봇 USD, `''`이면 장면 합치기 생략), `--lidar-height` / `--robot-height` / `--robot-radius`(기본: 로봇 USD에 기록된 값), `--view-range` / `--view-incidence`(관측 기준, 기본 8 m / 60°), `--small-perimeter`(이보다 작은 단면은 장애물로만, 기본 1.2 m), `--seed X Y`(경계가 열려 있을 때 홀 안쪽 점), `--log-name`, `--no-launch`, `--no-convert`, `--no-ext`.

### 결과: `output/<현장>/`

| 경로 | 내용 |
| --- | --- |
| `route/<현장>_route.usda` | 맵핑 경로 노드만 담은 레이어 (현장 모델 파일은 건드리지 않음) |
| `route/<현장>_env.usda` | 경로 레이어 + 현장 모델 |
| `route/<현장>_scene.usd` | 로봇 + 환경. Isaac Sim에서 주행할 때 여는 파일 |
| `route/<현장>_route.json`, `route/<현장>_route.png` | 경로 확인용 (노드 좌표, 단면과 경로 그림) |
| `route/scan_log.npz`, `route/amr_route.ply` | 주행 중 저장되는 스캔 로그, 주행 궤적 |
| `<현장>_standard.map2` | 기준맵 (가상 좌표계, `map2_converter.py`) |
| `<AMR 모델>/amr_<n>.map2` | n호기 실제 초기 pose에 맞춰 옮긴 배포용 맵 (`transform_map2.py`) |
| `eval/` | 검증 결과 (`eval/evaluate_maps.py`) |

### 경로를 정하는 방법

1. 현장 모델의 충돌체를 높이별로 자릅니다. 로봇 몸체 높이(0.03~0.26 m)에서 자른 단면은 로봇이 지나갈 수 없는 곳이고, LiDAR 높이(로봇 파일 값, 현재 0.25 m)에서 자른 단면은 LiDAR가 보는 면입니다.
2. 홀 쪽을 향한 면만 관측 대상으로 둡니다. 고깔처럼 작은 물체(단면 둘레 1.2 m 미만)와 반사판은 장애물로만 씁니다.
3. 관측 대상을 모두 보는 단순한 한 바퀴 경로를 계산합니다(아래 "맵핑 경로" 설명 참고).

주요 옵션: `--model`(다른 현장), `--lidar-height`, `--robot-height`, `--robot-radius`, `--seed X Y`(경계가 열려 있을 때 홀 안쪽 점), `--no-launch`.

## 4. 기준맵 만들기: `core/map2_converter.py`

보통은 `virtual_driving.py`가 Isaac Sim 창을 닫을 때 자동으로 실행합니다. 이미 있는 스캔 로그로 다시 만들 때만 직접 실행합니다. `output/`은 Git에 포함되지 않으므로, clone 직후에는 3단계(주행·스캔)를 먼저 해야 합니다.

- **Isaac Sim 안에서**: `AMR Tools` 창 → `Export map2` (메모리의 스캔 데이터를 바로 사용)
- **직접 실행**:

```powershell
.\python.bat $map\core\map2_converter.py --report                   # output/tr
.\python.bat $map\core\map2_converter.py --run output/other --report  # 다른 실행 폴더
```

출력 map2는 실행 폴더(`--run`, 기본 `output/tr`)의 가상 스캔(`scan_log.npz`)과 USD 주행 경로(그 폴더의 `*_scene.usd`)만으로 만들어 `output/<현장>/<현장>_standard.map2`에 저장합니다. 스캔 로그와 장면은 `output/<현장>/route/`에서 읽습니다. 예전 결과는 `--run legacy/tr_dxf`처럼 폴더를 주세요. 다른 map2는 필요 없습니다. 헤더는 `--map-id`, `--map-version`으로 바꿀 수 있습니다.

`--report`는 선분별 길이·공분산·관측 시점 수·입사각을 출력하고, 관측이 부족한 선분(`<- weak`)을 표시합니다. 이 구간은 AMR 위치 추정이 불안정할 수 있으니 재주행하거나 리플렉터 등 물리적 참조물 보강을 검토하세요.

### 선택: 기존 map2와 비교 / 경로 가져오기

둘 다 기본으로 꺼져 있고, 필요할 때만 씁니다.

- `--reference <map2>`: 생성 map2를 수동 맵핑 지도 등과 `map_eval.py`로 비교합니다. 결과는 `output\compare_scanned\`의 `metrics.json`(거리 평균·RMS·95%, τ=5/10/20 cm 재현율·정밀도, 방향 오차), `reference_segments.csv`(기준 지도 선분별 오차), 그림(matplotlib이 있을 때)입니다. 이미 만든 map2끼리는 `eval/map_eval.py compare`로 따로 비교해도 됩니다(6절).
- `--nav-from <map2>`: 생성 map2의 `Navigation.Nodes`(경로, radius, Home)와 헤더 Id·Level을 기존 map2에서 가져오고 Version만 1 올립니다. 이미 운영 경로가 있는 AMR에 넣을 때 씁니다. `Localization.Segments`는 항상 가상 스캔에서 만듭니다.

### 출력 map2 구성

| 섹션 | 출처 |
| --- | --- |
| `Localization.Segments` | LiDAR 스캔에 RANSAC 선분 피팅, 선분별 관측 기반 공분산 |
| `Navigation.Nodes` | USD 웨이포인트(`ant:nodeId`, `ant:linksTo`) = 가상 맵핑 경로. `--nav-from`을 주면 그 map2의 섹션 |
| `Navigation.Home` | USD의 `ant:homeNode`(맵핑 출발 노드). `--nav-from`이면 그 map2의 Home |
| 헤더 `Id` / `Level` / `Version` | 1 / 1 / 1 (`--map-id`, `--map-version`). `--nav-from`이면 그 map2의 Id·Level, Version + 1 |

## 5. AMR별 배포용 map2: `transform_map2.py`

기준맵을 실제 AMR 좌표계로 옮겨 `output/<현장>/<AMR 모델>/amr_<n>.map2`에 저장합니다(n: 호기 번호). 기준맵의 가상 초기 pose(Home 노드)가 실제 AMR 초기 pose에 오도록 회전한 뒤 이동합니다(Points, Segments, Circles, Nodes 모두). 기준맵은 바뀌지 않습니다.

```powershell
.\python.bat $map\transform_map2.py output\tr\tr_standard.map2 --pose 1.2 3.4 90           # x y [m], θ [도] -> 다음 빈 번호 amr_<n>
.\python.bat $map\transform_map2.py output\tr\tr_standard.map2 --pose 1.2 3.4 90 --num 2   # amr_2.map2 로 저장
.\python.bat $map\transform_map2.py output\tr\tr_standard.map2 --num 1                     # pose 를 site.json 에서 읽거나 터미널에서 입력
```

`--pose`가 없으면 `sites/<현장>/site.json`의 `amrs.<AMR 모델>.start_poses.<n>`을 쓰고, 그것도 없으면 터미널에서 묻고 `site.json`에 저장합니다. `<현장>`은 기준맵이 있는 폴더 이름입니다(`output/tr` → `tr`). AMR 모델은 `--amr`(기본: `site.json`의 첫 AMR), 호기 번호는 `--num`(기본: 그 폴더에서 안 쓴 가장 작은 번호), 가상 초기 pose는 `--sim`(기본: `site.json`의 `sim_pose`, 없으면 Home 노드), 출력 경로는 `-o`로 바꿀 수 있습니다. θ를 라디안으로 넣으려면 `--rad`를 붙입니다. 실행이 끝나면 저장 경로를 출력합니다.

## 6. 검증: `eval/`

수동 맵핑 지도(`TR_output_1021_new.map2`, Git 제외 — 아래 "Git에 없는 파일" 참고)와 가상 맵을 비교하는 논문 검증용 스크립트입니다. 모두 Isaac Sim 폴더에서 `python.bat`으로 실행하고, 상대 경로는 `map` 폴더 기준입니다.

| 스크립트 | 하는 일 | 결과 |
| --- | --- | --- |
| `map_eval.py` | map2 두 개 비교(`compare`), 실제 스캔 대비 여러 map2의 일치도(`scans`) | `-o` 폴더 (기본 `out_compare` / `out_scans`) |
| `evaluate_maps.py` | 스캔 로그 → 맵 → 수동 맵과 전체·부분별(mm) 비교, 측위 오차. E1 가상 대 현실, E2 LiDAR 높이 | `output/tr/eval/` (`summary.csv`, `parts_mm.csv`, `localization.csv`, 맵별 `.map2`, 그림) |
| `make_load_maps.py` | 수동 맵의 노드·반사판은 그대로 두고 선분만 가상 맵으로 바꾼 임포트 시험용 map2 | `output/tr/load_test/` |
| `drawing_map.py` | 도면(바닥 윤곽) 맵과 높이별 가상 맵 비교 (1회성 실험) | 저장소에 없는 `sites/tr/tr_flat.usdc`, `output_h/` 결과가 있어야 실행됨 |

```powershell
.\python.bat $map\eval\map_eval.py compare $map\TR_output_1021_new.map2 $map\output\tr\tr_standard.map2 -o $map\output\tr\compare --align
.\python.bat $map\eval\evaluate_maps.py                                        # output/tr 의 scan_log*.npz 전부
.\python.bat $map\eval\evaluate_maps.py --real-scans real_scans.csv            # 실주행 스캔 추가 (CSV 형식은 파일 맨 위 설명)
.\python.bat $map\eval\make_load_maps.py
```

`map_eval.py compare`의 `--align`은 두 지도의 좌표계가 다를 때(수동 지도 원점 ≠ 가상 좌표) ICP로 먼저 맞춘 뒤 지표를 계산합니다. `map_eval.py`는 numpy만 있으면 되므로 일반 Python으로도 실행할 수 있습니다(그림은 matplotlib이 있을 때만).

## 주행 방식과 파라미터

기본 주행은 **제자리 회전 → 직선 주행 → 노드 위 정지**입니다.

1. 다음 노드를 향해 제자리에서 회전 (전진 없음)
2. 시작점–노드를 잇는 직선을 따라 주행, 가속 후 노드 앞에서 감속
3. 노드 위 허용 오차 안에서 실제로 멈추면 도착 처리 (지나치면 천천히 후진해 맞춤)
4. 잠시 정지(settle) 후 다음 노드로 1번부터 반복

주행 중 진행 방향이 `re-align above` 이상 틀어지면 멈추고 다시 제자리 회전합니다. 도착할 때마다 콘솔에 `NAV: arrived node N miss=..cm`가 찍혀 정지 오차를 확인할 수 있습니다.

`AMR Tools` 창 → `AMR Params`에서 주행 중 실시간으로 바꿀 수 있습니다. `Reset to defaults`로 기본값 복원.

| 그룹 | 파라미터 | 기본값 | 설명 |
| --- | --- | --- | --- |
| — | turn in place | 켜짐 | 끄면 예전 방식(노드 전에 목표를 바꾸고 이동하며 회전, 모서리를 깎음) |
| Drive | max speed (m/s) | 1.5 | 직선 주행 최고 속도 |
| Drive | accel / brake (m/s²) | 1.0 | 가속도. 노드 앞 감속에도 사용 |
| Drive | line-follow gain | 1.5 | 직선 경로 이탈 보정 세기 |
| Turn in place | max turn rate (rad/s) | 0.8 | 제자리 회전 최고 각속도 |
| Turn in place | turn gain | 2.0 | 남은 각도 대비 회전 속도 |
| Turn in place | min turn rate (rad/s) | 0.15 | 회전 명령의 최솟값. 멈추면 자동으로 올라감 |
| Turn in place | align tolerance (deg) | 1.5 | 이 각도 안이면 회전을 끝내고 출발 |
| Turn in place | re-align above (deg) | 8.0 | 주행 중 이 각도 이상 틀어지면 멈추고 재정렬 |
| Arrival | position tolerance (m) | 0.05 | 도착으로 인정하는 위치 오차 |
| Arrival | settle time (s) | 0.3 | 노드에서 멈춘 뒤 대기 시간 |
| Arrival | smooth: switch at (m) | 1.2 | smooth 모드에서 다음 노드로 넘어가는 거리 |
| Safety | obstacle stop (m) | 1.5 | 전방 장애물이 이 거리 안이고 노드보다 가까우면 정지 대기 |

위 기본값은 `robots/scripts/amr_driving_script_node.py`의 `DEFAULTS`입니다. 실제로는 로봇 USD에 기록된 값(`robot.json` → `amr:param:*`, 예: TR AMR 최고 속도 1.0 m/s)이 먼저 적용되고, AMR Params 슬라이더로 바꾸면 그 값이 우선합니다. 바퀴 반지름·좌우 간격은 슬라이더가 아니라 `AMR Geometry & Sensor`(robot.json)에서 바꿉니다.

## 참고

- `robots/mobile.usd`와 로봇 USD의 script node 경로는 `./robots/scripts/...`로 저장되어 있고, `virtual_driving.py`가 장면을 만들 때(`core/map_builder.py`의 `compose_scene`) 이 저장소의 절대 경로로 다시 연결합니다. 로봇 USD를 Isaac Sim에서 직접 열면 script node가 스크립트를 찾지 못하니, 항상 `virtual_driving.py`로 만든 `output/<현장>/route/<현장>_scene.usd`를 쓰세요.
- script node 출력 폴더(스캔 로그·궤적)는 `virtual_driving.py`가 넘겨준 실행 폴더(환경변수 `AMR_MAP_OUTPUT_DIR`)이며, 장면을 직접 열었을 때는 열린 USD 파일이 있는 폴더입니다.
- 로봇 prim 경로는 `/World/simplerobot`이고, 스캔 스크립트는 로봇 prim의 `amr:lidarPaths`에 적힌 LiDAR(앞 `front_sensor/Lidar`, 뒤 `front_sensor/LidarRear`)를 읽습니다. 앞 LiDAR는 주행 중 장애물 감지에도 씁니다.
- 가상 스캔의 로봇 pose는 물리 엔진의 ground truth를 사용합니다 (SLAM 아님).

## 문제 해결

- **`No module named 'torch'` / `'PIL'`로 확장 로딩 실패**: 같은 Isaac Sim을 Isaac Lab과 함께 쓰는 PC에서, Isaac Lab 설치 스크립트(conda 환경)가 Isaac Sim 내장 패키지(torch, Pillow 등)를 지웠을 수 있습니다. conda를 끈 상태에서 Isaac Sim 4.5 기본 버전을 Isaac Sim 내장 Python에 `--no-deps`로 다시 설치하세요 (`.\python.bat -m pip install --no-deps torch==2.5.1+cu118 torchvision==0.20.1+cu118 torchaudio==2.5.0+cu118 --index-url https://download.pytorch.org/whl/cu118` 등). Isaac Lab은 항상 `conda activate isaaclab` 후 실행하세요.
- **Isaac Sim 내장 Python에 패키지를 넣을 때**: numpy 등 이미 들어 있는 패키지는 설치하지 마세요. 먼저 `.\python.bat -m pip show <패키지>`로 확인하고, 필요하면 `--no-deps`로 설치합니다.

## (보관) 예전 방식

아래는 지금 쓰지 않는 스크립트의 기록입니다. 파일은 `archive/legacy/`에 있고 `archive/`는 Git에 포함되지 않습니다.

### 도면(DXF)에서 시작하기: `archive/legacy/dxf_to_usd.py`

예전 방식의 기록입니다. 파일은 `archive/legacy/`로 옮겼고, 다시 쓰려면 `dxf_to_usd.py`를 map 폴더로 복사한 뒤 실행하세요(로봇·스크립트 경로를 map 폴더 기준으로 찾기 때문). 입력은 `archive/sites/tr/source/map.dxf`, 결과는 `output/tr_dxf/`에 모입니다. 지난 실행 결과는 `legacy/tr_dxf/`에 있습니다. 아래의 "맵핑 경로" 설명은 `virtual_driving.py`도 같은 계산을 씁니다.

#### 도면 → 가상 환경 → 주행·스캔

```powershell
.\python.bat $map\dxf_to_usd.py
```

1. 도면에서 벽 선분을 추출해 `output/tr_dxf/map.usda`를 만듭니다 (이중선 벽은 중심선으로 합침).
2. `mobile.usd`를 복사해 맵을 붙인 `output/tr_dxf/map_scene.usd`를 만들고, 로봇을 시작 웨이포인트에 놓습니다. 맵은 항상 도면 좌표 그대로 배치되므로(로봇 씬에 남은 이동값은 제거), 만들어지는 map2도 도면 좌표계입니다.
3. Isaac Sim이 열리고 시뮬레이션이 자동으로 시작됩니다. AMR이 웨이포인트를 따라 주행하며 다음 파일을 500 프레임마다 저장합니다.
   - `output/tr_dxf/scan_log.npz`: 스캔별 로봇 pose + LiDAR 점 (map2 변환 입력)
   - `output/tr_dxf/amr_route.ply`: 주행 궤적 (CloudCompare 등으로 확인)

도면 레이어를 모르면 먼저 확인하세요.

```powershell
.\python.bat $map\dxf_to_usd.py --dxf my_factory.dxf --stats
.\python.bat $map\dxf_to_usd.py --dxf my_factory.dxf --layers WALL COLUMN --unit mm
```

자주 쓰는 옵션

| 옵션 | 기본값 | 설명 |
| --- | --- | --- |
| `--layers` | `WALL WALLS` | 벽으로 쓸 레이어. 대소문자 무시, 도면에 없으면 전 레이어 사용 |
| `--unit` | `auto` | 도면 단위. `auto`는 DXF 헤더 `$INSUNITS`(없으면 mm, 헤더대로 읽어 2 km가 넘으면 mm로 봄), 또는 `mm`, `cm`, `m`, `in`, `ft` |
| `--surface` / `--no-surface` | `--surface` | 선분이 LiDAR가 본 벽 **표면**인지(map2에서 만든 DXF), CAD 벽 **중심선**인지 |
| `--wall-side` | surface면 `auto`, 아니면 `center` | 벽 상자 위치. `auto`는 웨이포인트에서 칠한 자유공간의 반대편에 상자를 붙임 |
| `--route` | `coverage` | 맵핑 주행 경로. `coverage`=벽이 다 보이는 관측점을 골라 한 바퀴 도는 경로, `auto`=격자 경로, `config`=`CONFIG["waypoints"]`, `map2`=`--waypoints-map2`의 노드(실제 AMR 운영 경로) |
| `--robot-radius` | `0.8` | `coverage` 로봇이 벽에서 떨어져야 하는 거리(m). 로봇 반폭 + 여유 |
| `--view-range` / `--view-incidence` | `8.0` / `60` | `coverage` "벽을 잘 봤다"의 기준: 거리(m)와 입사각(도). LiDAR 사양에 맞춰 조정 |
| `--route-spacing` / `--route-clearance` | `3.0` / `1.2` | `auto` 격자 노드 간격, 노드·링크와 벽 사이 최소 거리(m) |
| `--waypoints-map2` | — | `--route map2`일 때 노드를 읽을 map2 |
| `--save-route` | — | 만든 주행 경로를 JSON으로 저장 (확인용) |
| `--collapse` | `0.25` | 이중선 벽을 중심선으로 합칠 최대 두께(m), `0`이면 끔 (`--surface`면 사용 안 함) |
| `--wall-height` / `--wall-thickness` | `4.0` / `0.20` | 생성할 벽 크기(m) |
| `--start-wp` | 경로가 정함 | 로봇 시작 노드 (`auto`: 경로 중심에 가장 가까운 노드, `map2`: Home, `config`: 첫 노드) |
| `--out-dir` | `output` | 생성물 폴더 |
| `--no-ext` | — | AMR Tools 확장 자동 활성화 끄기 |

맵핑 주행 경로는 기본으로 도면에서 자동 계산합니다(`--route coverage`). 맵마다 손으로 경로를 짜지 않기 위한 것으로, 도면을 알고 있으니 주행 전에 어디서 어떤 벽이 보이는지 계산할 수 있다는 점을 이용합니다.

목표는 두 가지입니다. **반드시 스캔해야 할 벽은 다 보고, 경로는 최대한 단순하게.**

- **반드시 볼 벽**: 로봇이 갈 수 있는 곳(벽에서 `--robot-radius` 이상)에서 `--view-range` 이내, 입사각 `--view-incidence` 이하로 가림 없이 보이는 벽 전부. 어디서도 그렇게 안 보이는 곳(기둥과 벽 사이 좁은 틈 등)만 빠집니다.
- **단순함**: 길이 + 회전량 + 노드 수로 잰 비용. 노드마다 감속·정지·제자리 회전이 생기므로, 노드가 적고 곧은 경로가 좋은 경로입니다.

계산 순서

1. 벽 표면을 0.1 m 간격으로 샘플링하고, 0.5 m 간격 후보 위치마다 어떤 샘플이 기준대로 보이는지 계산합니다.
2. 후보 경로를 두 종류 만듭니다.
   - **가장자리 루프**: 벽에서 일정 거리(1.3 ~ 4.8 m) 떨어져 홀을 한 바퀴 도는 다각형. 사람이 맵핑할 때 도는 방식입니다. 루프에서 안 보이는 벽이 있으면, 그 벽을 보는 지점만 곁가지로 끼워 넣습니다.
   - **관측점 순회**: 못 본 벽을 가장 많이 보는 위치부터 골라(집합 덮개) 최단 순서(최근접 이웃 + 2-opt)로 잇는 경로. 랙 통로처럼 안쪽 깊이 들어가야 하는 도면에 맞습니다.
3. 단순화: 로봇은 노드에서만이 아니라 달리는 내내 스캔하므로 경로 전체에서 보이는 벽으로 따집니다. 반드시 볼 벽을 계속 다 보는 한, 노드(또는 연속 2~4개)를 빼고 앞뒤를 직선으로 잇습니다.
4. 비용이 가장 작은 후보를 고릅니다. 노드는 한 방향 닫힌 루프로 이어지므로 **한 바퀴만 돌면** 스캔이 끝납니다.

실행하면 이렇게 출력합니다.

```
  맵핑 경로(coverage): 벽 123 m 중 97.7% 를 8 m·60° 기준으로 관측 (로봇이 갈 수 있는 곳에서 볼 수 있는 최대 97.7%)
[2/2] map.usda: 벽 31 / 노드 8 (coverage: 가장자리 루프 (벽에서 1.3 m), 노드 8, 한 바퀴 78 m, Home 1)
```

`--save-route route.json`을 주면 고른 경로와 함께 다른 후보들(`coverage.options`: 종류, 노드 수, 길이, 비용, 관측률, 좌표)도 저장됩니다.

| 도면 | 고른 경로 | 노드 | 한 바퀴 | 벽 관측 (최대) | 계산 |
| --- | --- | --- | --- | --- | --- |
| TR 홀 `map.dxf` (19.5×29.4 m) | 가장자리 루프 | 8 | 78 m | 97.7% (97.7%) | 8 s |
| `simple.dxf` (40×24 m, 기둥 2) | 가장자리 루프 + 기둥 사이 곁가지 | 6 | 101 m | 99.5% (99.5%) | 16 s |
| 랙 창고 (30×20 m, 랙 3열, 기둥 4, 도크) | 관측점 순회 (통로마다 들어갔다 나옴) | 17 | 122 m | 99.7% (99.8%) | 7 s |

참고로 격자 경로(`--route auto`, 3 m 간격)는 TR 홀에서 노드 44, 총 198 m에 같은 기준 관측률 92.3%입니다. 격자는 벽에서 일정 거리 떨어진 영역에 `--route-spacing` 간격 노드를 깔고 이웃끼리 이으며, 주행 스크립트가 덜 지나간 링크부터 고릅니다. 경로를 직접 정하려면 `--route config`로 `CONFIG["waypoints"]`(`(id, 이름, x, y, heading(도), 연결 노드)`)를 쓰세요.

실제 AMR의 운영 경로(map2 `Navigation.Nodes`)는 작업용이라 맵핑에는 맞지 않습니다. 홀 중앙의 작은 루프만 돌면 장애물 뒷면이나 먼 벽이 관측되지 않아, 실제 지도와의 차이가 경로 탓인지 파이프라인 탓인지 구분할 수 없습니다. 필요하면 `--route map2`로 쓸 수는 있습니다.

#### 기존 map2에서 만든 DXF로 시작할 때 (TR 현장 `archive/sites/tr/source/map.dxf`)

레이아웃 도면이 없어서 수동 지도(`TR_output_1021_new.map2`)의 선분으로 `map.dxf`를 만든 경우입니다. 그 map2는 DXF를 만드는 데만 썼고, 이후 파이프라인(DXF → USD → 가상 주행 → map2)에는 필요 없습니다. `CONFIG`가 이미 이 경우에 맞춰져 있어 옵션 없이 실행하면 됩니다.

- map2 선분은 벽 중심선이 아니라 LiDAR가 본 **표면**이라(`surface: True`), 벽 상자를 표면 뒤(자유공간 반대편)에 붙여 표면 위치를 그대로 유지합니다. 어느 쪽이 자유공간인지는 웨이포인트에서 격자를 칠해 판단하므로, 선분 방향이 제각각이어도 됩니다. 실행하면 `벽 상자 배치(auto): 표면 뒤 N, 가운데 M`이 찍히는데, 외벽에 30 cm보다 넓은 틈이 있으면 경고와 함께 일부가 가운데 배치됩니다.
- DXF가 map2에서 왔으므로 좌표계가 원래 지도와 같고, 만들어지는 map2도 같은 좌표계입니다.
- 나중에 검증할 때만 기존 map2를 옵션으로 줍니다(4절 "선택: 기존 map2와 비교").

### map2 → Isaac Sim 역변환: `archive/legacy/map2_to_usd.py`

지금은 쓰지 않아 `archive/legacy/`로 옮겼습니다. 쓰려면 `map2_to_usd.py`를 map 폴더로 다시 옮긴 뒤 실행하세요.

이미 있는 map2를 Isaac Sim 씬으로 되돌립니다. 실제 AMR로 수동 맵핑한 map2를 가상 환경에서 확인하거나, 이 도구로 만든 map2를 다시 주행해 비교할 때 씁니다.

```powershell
.\python.bat $map\map2_to_usd.py --map2 output\scanned.map2
```

| map2 섹션 | 변환 결과 |
| --- | --- |
| `Localization.Segments` | 선분마다 충돌 벽 하나 |
| `Navigation.Nodes` | 웨이포인트 (`ant:nodeId`, `ant:linksTo`) |
| `Navigation.Home` | 로봇 시작 노드 (`--start-wp`로 변경 가능) |

그 밖의 섹션(리플렉터 등)은 변환하지 않고, 실행할 때 `not converted: ...`로 개수를 알려 줍니다.

생성물은 `output\<map2 이름>\` 폴더에 따로 모입니다. 예를 들어 `scanned.map2`면 `output\scanned\scanned.usda`(맵)와 `scanned_scene.usd`(로봇 포함 씬)가 생기고, 주행 중 스캔 로그도 같은 폴더에 저장됩니다. 그래서 도면 경로(`dxf_to_usd.py`)의 `output\scan_log.npz`를 덮어쓰지 않습니다. 실행이 끝나면 그 스캔 로그를 다시 map2로 만드는 `map2_converter.py` 명령을 출력합니다.

| 옵션 | 기본값 | 설명 |
| --- | --- | --- |
| `--map2` | (필수) | 입력 map2 파일 |
| `--out-dir` | `output\<map2 이름>` | 생성물 폴더 |
| `--robot` | `mobile.usd` | 로봇 씬. `--robot ""`이면 맵만 생성 |
| `--start-wp` | map2의 Home 노드 | 로봇 시작 노드 번호 |
| `--wall-height` / `--wall-thickness` | `4.0` / `0.20` | 생성할 벽 크기(m) |
| `--wall-side` | `right` | 벽 상자를 선분 기준 어디에 둘지 (아래 설명) |
| `--min-len` | `0` | 이보다 짧은 선분은 버림(m) |
| `--no-open` | — | USD 파일만 만들고 Isaac Sim 창은 띄우지 않음 |

**벽 위치 (`--wall-side`)**: map2 선분은 벽의 중심선이 아니라 LiDAR가 본 벽 **표면**입니다. 선분 방향(p1 → p2)의 왼쪽이 보이는 면이므로, 기본값 `right`는 벽 상자를 선분 오른쪽(벽 안쪽)에 붙여 표면이 선분과 정확히 겹치게 합니다. 다른 도구로 만든 map2에서 벽이 통로 쪽으로 튀어나와 보이면 `left`, 방향 정보가 없는 map2라면 `center`(선분을 상자 가운데에 둠)를 쓰세요.

**주의**: 이 씬에서 `AMR Tools` 창의 `Export map2`를 누르면 기본 출력 경로가 `output\scanned.map2`라서, 입력으로 쓴 같은 이름의 파일을 덮어쓸 수 있습니다. 출력 경로를 바꾸거나 위에 출력된 `map2_converter.py` 명령을 쓰세요.

