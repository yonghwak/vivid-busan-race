# 자율운항보트 — 코드 작업 컨텍스트

이 문서는 Claude Code가 이 저장소에서 작업할 때 먼저 읽는 배경 설명이다.
작성 기준일 **2026-11-25**. KABOAT 2026 대회(2026-11-15 종료) 직후 상태.

> **신뢰도 표기**
> - ✅ **확인** — 실제 코드/로그/실물에서 확인된 사실
> - ⚠️ **상충** — 문서 간 내용이 다름. 작업 전 실물로 확인 필요
> - ❓ **미확인** — 이 문서를 만든 시점에 원본을 보지 못함. 추측 금지, 물어볼 것

---

## 0. 작업 규칙 (Claude Code용)

1. **상수를 멋대로 바꾸지 마라.** 아래 상수표의 값은 전부 실물 테스트나 시뮬로 정해진 값이고, 주석에 날짜와 근거가 붙어 있다. 바꿀 때는 근거를 주석으로 남길 것.
2. **한 번에 하나만 바꾼다.** 2026-11-15에 "회피 끄기 + 정지거리 낮추기"를 동시에 적용해서 도크에 충돌했다. 원인 분리가 불가능해진다.
3. **"막혔을 때" 동작에는 반드시 시간 제한을 둔다.** 과거 두 번 무한 루프를 만들었다 (§12 참고).
4. **`scan_min_range`보다 작은 거리 임계값은 영구히 작동하지 않는다.** 라이다 전처리에서 그 아래 점을 0으로 지워버리기 때문이다. 새 거리 상수를 정할 때 항상 비교할 것.
5. **각도 부호 규약을 틀리면 배가 정확히 반대로 간다.** §8을 먼저 읽을 것.
6. 코드 주석·로그는 **한국어**로 쓴다. 현장에서 터미널 로그를 보고 판단한다.
7. 로그 문자열에 현재 상태 숫자를 같이 넣는다. 현장에서 로그만 보고 파라미터를 조정한다.

---

## 1. 선체·구조 제원

| 항목 | 값 | 비고 |
|---|---|---|
| 형식 | **쌍동선(카타마란)** | ✅ |
| 전체 크기 (CAD) | **약 1,001 × 609 × 617 mm** | ✅ |
| 선폭 (코드 가정) | **0.6 m** — 반폭 0.3 m | ✅ 회피 여유 계산의 기준 |
| 컨트롤 박스 | **340 × 230 × 176 mm** | ✅ 김치통 사용 |
| 선체 재료 | ❓ | 2026-05 문서에 "자체 3D 프린팅"으로 기재. 이후 Hull팀이 제작했고 재료 변경 여부 미확인 |

### 컨트롤 박스 2층 배치 ✅

```
[뚜껑 위]   GPS 안테나 · RC 수신기 안테나 · 비상정지 장치

[2층 판]    왼쪽: 좌현 아두이노 | 가운데: SMC-3000 | 오른쪽: 우현 아두이노
            (ESC 2개는 벽면에 부착, 스러스터와 직결)

[1층]       앞쪽: Jetson Orin Nano
            뒤쪽: 배터리 4개 (추진용 리튬 2 + 센서·Jetson 전원용 2)
```

**선체 형상이 코드에 반영된 것** ✅
- 카메라 장착 위치를 선체 구조에 맞춰 결정
- 선체 저항을 고려해 스러스터 출력값을 조정
- 회전·정지 시 안정성을 고려해 제어 반응을 더 부드럽게 (→ `TURN_RATE`, `PIVOT_*` 상수)

---

## 2. 하드웨어 — 현재 구성

### ⚠️ 중요: 2026-05-29 장비목록(`kaboat_equipment_list.md`)은 낡았다

| 항목 | 5월 문서 | **현재 (실제)** |
|---|---|---|
| 라이다 | YDLIDAR TG15 (메인) | **RPLIDAR S3 (sllidar_ros2)** ✅ |
| 카메라 | Logitech C920 USB 웹캠 | **Stereolabs ZED 2i** ✅ |
| 아두이노 | 1개 (D9/D10에 ESC 2개) | **2개 — 좌현/우현 각 1개** ✅ |
| 배터리 | 4S LiPo 1개 | **4개 (추진 2 + 센서 2)** ✅ |
| GPS heading | 듀얼 안테나 검토 | **단일 안테나 + 내장 INS** ✅ |

### 현재 장비표

| 분류 | 모델 | 포트/인터페이스 | 상태 |
|---|---|---|---|
| 메인 컴퓨터 | NVIDIA Jetson Orin Nano Dev Kit | — | ✅ JetPack 6.2.1 / L4T 36.4 |
| GPS·INS | **SYNEREX SMC-3000 Robotics** | `/dev/ttyUSB0`, **baud 921600** | ✅ |
| GNSS 안테나 | SYNEREX SA-1000 | SMA | ✅ 단일 사용 |
| 라이다 | **RPLIDAR S3** | `/dev/ttyUSB1` | ✅ |
| 카메라 | **ZED 2i** (스테레오 + 깊이) | USB 3.0 직결 | ✅ |
| MCU | **Arduino UNO ×2** | 좌현 `/dev/ttyACM0`, 우현 `/dev/ttyACM1` | ✅ |
| ESC | Blue Robotics Basic ESC 500 ×2 | PWM 1100~1900 µs | ✅ |
| 스러스터 | **Blue Robotics T500 ×2** | 좌현·우현 차동 | ✅ |
| 비상정지 | 물리 버튼 (아두이노 6번 핀) + RC | — | ✅ |

**⚠️ 상충 — 확인 필요**
- RPLIDAR S3의 방수 여부: 5월 문서는 "비방수, 대회 미투입", 이후 기록은 "방수 라이다 업그레이드로 S3 선택". 실제로 대회에 투입했고 비 오는 날 작동했다. 방수 등급은 실물 확인할 것.
- GNSS 안테나 HARXON HX-CVX608A를 보유하고 있으나 미사용. SMC-3000이 듀얼 안테나 heading을 지원하지 않아 계획 폐기.
- 배터리 4개의 정확한 셀수·용량 ❓ (5월 문서의 4S 7200mAh 100C는 추진용 1개 기준으로 보임)

### 포트 고정 ⚠️
USB 포트는 재부팅마다 바뀔 수 있다. **by-id 고정 또는 udev 규칙을 쓸 것.** 과거에 GPS와 라이다가 포트를 서로 빼앗아 `Failed to open /dev/ttyUSB0` 가 났다.

```bash
ls -l /dev/serial/by-id/
# 예: /etc/udev/rules.d/99-boat.rules
SUBSYSTEM=="tty", ATTRS{serial}=="<시리얼>", SYMLINK+="lidar"
SUBSYSTEM=="tty", ATTRS{serial}=="<시리얼>", SYMLINK+="gps"
```

### 전원 계통 ✅

| 라인 | 전압 | 부하 | 변환 |
|---|---|---|---|
| 모터 | 14.8 V (4S) | ESC ×2 → T500 ×2 | 배터리 직결 |
| GPS | 12 V | SMC-3000 | Buck |
| 컴퓨터 | 5 V | Jetson + 아두이노 ×2 | Buck |
| 센서 | 5 V | 라이다 · ZED | Jetson USB |

LiPo 안전: 셀당 3.3 V(4S 13.2 V)에서 사용 중단, 3.0 V(12.0 V) 아래는 영구 손상.

**배선팀과의 인터페이스 규칙** ✅ — 배선 순서에 따라 프로그램이 인식하는 센서 채널이 달라진다. 특정 배선을 특정 포트에 꽂도록 지정하고, 연결 순서를 맞추고, 전압을 최대한 동일하게 맞춘다.

---

## 3. 소프트웨어 스택

- Ubuntu 22.04 + **ROS 2 Humble**
- Python 3.10 (f-string 안에 같은 종류 따옴표 중첩 불가 — 과거 SyntaxError 원인)
- 개발: 맥북 또는 GitHub → 젯슨으로 pull → 하드웨어 테스트

### 워크스페이스 ⚠️ 여러 개가 공존한다

| 경로 | 용도 |
|---|---|
`~/testautonomy_ws` | **대회에 실제 쓴 것.** `camera_node`, `field_config.py` 가 여기 있다 ✅
`~/kaboat_auto_ws` | 팀원(kbm11/boom) 쪽 워크스페이스 ✅
`~/kaboat_ws` | 공용 참조 풀. `experiments/<이름>/` 에 팀원별 버전 ✅
`~/ros2_ws` | `zed_perception` 등 ❓

**런치가 카메라 노드를 testautonomy_ws 것으로 명시 실행한다** (kaboat_ws 쪽이 아니라). 같은 패키지가 두 워크스페이스에 있으니 `ros2 pkg prefix kaboat_camera` 로 어느 쪽이 잡히는지 항상 확인할 것.

### 홈 디렉토리 단독 스크립트 (git 밖) ✅

| 파일 | 역할 |
|---|---|
`~/kaboat_all_in_one.py` | **미션 전체를 도는 단일 노드.** 대회 본 경기에 쓴 것 |
`~/allinone_sensors.launch.py` | 장비 노드 일괄 실행 |
`~/tour_run.py` | 토너먼트(회피만) 전용. 올인원 소스를 읽어 상수만 덮어씀 |
`~/dock_run.py` | 미션3 단독 (올인원과 완전 독립) |
`~/lidar_look.py` | 라이다가 어느 방향에 뭘 보는지 실시간 출력 |
`~/hd_check.py` | 선수각 점검 |
`~/cam_log.py` · `~/cam_view.py` | 카메라 탐지 기록 / 웹 실시간 보기 (포트 8080) |
`~/depth_buoys.py` | ZED 깊이로 부표 찾아 `depth/buoys` 발행 |
`~/gps_orbit_smc.py` | 좌표 기준 선회 (미션4 원형) |
`~/one_point.py` · `~/shift_point.py` | 좌표 기록 / 좌표 이동 |

---

## 4. 노드 연결 구조

```
                      ┌──────────────────────────────────┐
  [SMC-3000]──USB0────▶ smc_3000_node (pkg: smc_3000)    │
   GPS+INS  921600    │   /smc3000/drpva   (DrpvaA)      │
                      │   /smc3000/imuatta (ImuattA)     │
                      └──────────────────────────────────┘
                                      │
  [RPLIDAR S3]─USB1──▶ sllidar_ros2 ──┼──▶ /scan (LaserScan)
                                      │
  [ZED 2i]──USB3.0──▶ zed_wrapper ────┤  /zed/zed_node/rgb/color/rect/image
                       (zed2i)        │  /zed/zed_node/depth/depth_registered
                                      │          │
                      kaboat_camera/camera_node ─┼──▶ camera/detections (String/JSON)
                                      │          │     camera/debug_image
                                      │          │     camera/mask_{R,G,B,K}
                      depth_buoys.py ─┘          └──▶ depth/buoys (String/JSON)
                                      │
                                      ▼
                    ┌─────────────────────────────────────┐
                    │  kaboat_all_in_one.py  (판단 전부)   │
                    │   구독: drpva, imuatta, scan,       │
                    │         camera/detections,          │
                    │         depth/buoys                 │
                    │   발행: /cmd_final (Twist)          │
                    │         mission/active (String)     │
                    └─────────────────────────────────────┘
                                      │ /cmd_final
                                      ▼
                    thruster_output (pkg: zed_mission)  ❓ 내부 미확인
                                      │
                   ┌──────────────────┴──────────────────┐
         ACM0 ▼ 좌현 아두이노                  우현 아두이노 ▼ ACM1
              └─ ESC ─ T500 (좌)              ESC ─ T500 (우) ─┘
```

### 토픽 표 ✅

| 토픽 | 타입 | 방향 | 내용 |
|---|---|---|---|
`/smc3000/drpva` | `smc_3000_msgs/DrpvaA` | 입력 | `lat, lon, heading, ve, vn, sol_status` |
`/smc3000/imuatta` | `smc_3000_msgs/ImuattA` | 입력 | `heading, sol_status` (더 빠른 선수각) |
`/scan` | `sensor_msgs/LaserScan` | 입력 | 라이다 360° |
`camera/detections` | `std_msgs/String` (JSON 배열) | 입력 | 색 탐지 |
`depth/buoys` | `std_msgs/String` (JSON 배열) | 입력 | 깊이 기반 부표 |
`/cmd_final` | `geometry_msgs/Twist` | 출력 | `linear.x` 전진, `angular.z` 회전 |
`mission/active` | `std_msgs/String` | 출력 | 현재 미션 이름 |

**`sol_status` 에 `SOL_COMPUTED` 가 들어있지 않으면 그 메시지는 버린다.** ✅ 정렬 전 데이터는 쓸 수 없다.

---

## 5. 메시지 스키마

### `camera/detections` — JSON 배열 ✅

```json
[{
  "color":     "R" | "G" | "B" | "K",
  "angle":     0.1234,          // rad, 배 기준. 양수 = 왼쪽
  "zone":      "left"|"center"|"right",
  "is_target": false,
  "shape":     "blob",          // 모양 판정은 현재 안 함
  "area":      1234,            // 바운딩박스 픽셀 면적
  "kind":      "buoy" | "wall", // wall = 빨강 누운 파이프
  "distance":  5.2,             // m. ZED 깊이가 없으면 키 자체가 없음
  "angle_left":  0.5,           // kind=wall 일 때만
  "angle_right": 0.2
}]
```

- `distance` 가 **없을 수 있다.** 항상 `None` 체크.
- `shape` 는 `'blob'` 고정. 과거 Hu-moment → 꼭짓점 세기 → 결국 모양 판정 포기. **색만 믿는다.**
- 대회장 색-모양 짝은 고정: **B=네모, G=원, R=세모** (`DOCK_MATCH = 'color'` 근거)

### `depth/buoys` — JSON 배열 ✅

```json
[{"angle": 0.12, "distance": 5.2, "width": 0.35}]
```
거리순 정렬. `angle` 양수 = 왼쪽.

### camera_node 내부 상수 ✅

| 상수 | 값 | 의미 |
|---|---|---|
`COLOR_RANGES` | G `(30,35,25)~(95,255,255)` / B `(95,60,25)~(135,255,255)` / K `(0,0,0)~(180,90,55)` | HSV |
`RED_RANGES` | `(0,90,60)~(10,255,255)` + `(170,90,60)~(180,255,255)` | 빨강은 HSV 0/180에서 끊겨서 두 구간 |
`HORIZONTAL_FOV_DEG` | 100.0 | |
`MIN_PIXEL_COUNT` | 70 | 최소 박스 크기 |
`MAX_ASPECT` / `MIN_FILL` | 3.0 / 0.40 | 반사·줄 걸러내기 (빨강 벽은 예외) |
`SKY_TOP_RATIO` | 0.15 | 화면 **위 15%** 무시 (하늘·건물) |
`DECK_BOT_RATIO` | **0.35** | 화면 **아래 35%** 무시 — 2026-11-15에 파란 폰툰을 도킹 목표로 오인(0.7 m로 잡힘)해서 추가 |

---

## 6. 아두이노 — 프로토콜과 안전 로직 ✅

**좌현·우현이 각각 독립된 아두이노.** 젯슨에서 각 포트로 PWM 값만 보낸다.

```
Jetson → Arduino :  "1600\n"      (PWM 마이크로초, 숫자만. 아두이노는 아무것도 되돌려보내지 않음)
PWM_MIN 1050  /  PWM_NEU 1500 (정지)  /  PWM_MAX 1950
SLEW_US  450   RC 모드 변화율 (빠름)
SLEW_AUTO 12   AUTO 모드 변화율 (부드러움)
COMMAND_TIMEOUT 3000 ms  — 명령이 끊기면 중립으로
ARMING_TIME     3000 ms  — 켠 직후 3초는 출력 안 함
```

**핀 배치**

| 핀 | 용도 |
|---|---|
D9 | ESC 출력 |
D3 | RC 스틱 입력 (인터럽트) |
D10 | RC CH10 (AUTO/수동 전환) |
**D6** | **물리 비상정지 버튼** (내부 풀업) |

**비상정지 버튼은 NC/NO를 자동 판별한다** — 켜지는 순간의 상태를 '평소'로 잡고 반대가 되면 '눌림'. **그래서 전원을 켤 때 버튼을 누르고 있으면 안 된다.** 디바운스 30 ms, 한 번 눌리면 래치된다.

안전 우선순위: **물리 버튼 > RC > AUTO**. 규정상 상태 표시등은 원격=초록, 자율=노랑, 비상=빨강.

### Twist → PWM 변환 (개념) ⚠️
5월 문서의 식은 아두이노 1개 시절 것이다. 현재 변환은 `thruster_output` 노드(pkg `zed_mission`) 안에 있고 **그 소스를 확인하지 못했다** ❓. 아래는 참고용 원형:

```python
left_pwm  = 1500 + linear_x * 400 - angular_z * 200
right_pwm = 1500 + linear_x * 400 + angular_z * 200
# 1100~1900 클램프
```

판단 코드에서 쓰는 명령 범위는 **−1.0 ~ +1.0**이 아니라 **대략 −0.4 ~ +0.7**이다. (`M5_SPEED = 0.70` 이 최대치로 쓰인 값)

---

## 7. 좌표 파일

```
~/testautonomy_ws/src/kaboat_navigation/kaboat_navigation/field_config.py
```
올인원이 이 파일을 읽는다 (`FIELD_CONFIG_PATH`). ❓ 내용 미확인.

구조 ✅
- `MISSION_TARGETS` — 미션별 시작/종료 좌표. 키 이름: `m0s/m0e`(장소이동) `m1s/m1e`(항로추종) `m2s/m2c/m2e`(위치유지, m2c=구역 중심) `m3s/m3e`(도킹) `m4s/m4e`(탐색) `m5s/m5e`(장애물회피)
- `DOCK_SECTORS` — `{'left':…, 'center':…, 'right':…}` 도크 세 칸 좌표
- `MISSION_TARGETS_CONFIG` — 미션별 목표 색/모양을 한 곳에서 지정
- 좌표가 `None` 인 미션은 **자동으로 건너뛴다**

좌표 기록: `python3 ~/one_point.py` / 이동: `python3 ~/shift_point.py`

---

## 8. 좌표계·부호 규약 — 틀리면 반대로 간다 ✅

| 대상 | 규약 |
|---|---|
**방위(bearing)** | 북 = 0, **시계방향 +** (rad) |
**선수각 `psi`** | 같음 |
**라이다 각도** | 배 기준, **왼쪽 = +** |
**카메라 `angle`** | 배 기준, **왼쪽 = +** |
**`angular.z`** | **양수 = 좌회전** |
**`xte` (통로 이탈)** | 진행방향 기준 **오른쪽 = +** |

따라서:
- 목표 방위 오차 `e = wrap(목표방위 − psi)`, 양수면 목표가 오른쪽 → **회전 = −kp·e**
- 절대 방위 → 배 기준 각도: `th = −wrap(절대방위 − psi)`
- 카메라 각도 → 절대 방위: `brg = wrap(psi − angle)`
- 라이다 점 → 배 좌표: `x = r·cos(a)` (앞), `y = r·sin(a)` (왼쪽)

**라이다 전처리** ✅: `scan_offset_deg` (기본 **180**) 를 더하고, `scan_invert` 면 부호 반전, `scan_min_range`(기본 **0.45**) 보다 가까운 점은 **0.0으로 지운다**(= 배 자기 몸통 무시). 이후 모든 소비자가 `r > 0.05` 조건을 쓴다.

> 2026-11-14 측정: 배 **왼쪽 +100°, 0.33 m** 에 자기 구조물(방수 비닐 추정)이 찍혔다. `scan_min_range` 를 그보다 작게 내리면 그게 "왼쪽 벽"으로 들어와 제어를 망친다.

---

## 9. 올인원 구조 (`kaboat_all_in_one.py`)

### 미션 순서 ✅
```python
TASK_ORDER = ['transit', 'gate', 'hold', 'dock', 'orbit', 'avoid']
#              장소이동   항로추종  위치유지  도킹    탐색(선회) 장애물회피
#              미션0      미션1    미션2    미션3   미션4      미션5
```

### 공통 패턴 ✅
모든 미션이 같은 3단계를 돈다.
```
GO_START  →  TASK  →  GO_END
시작점 이동   미션 수행   종료점 이동
```
- `Brain.step(t)` 이 `(fwd, turn, info)` 를 돌려준다. 10 Hz.
- 미션별 상태는 `self.pt` (dict), 세부 단계는 `self.pt['sub']`
- `TASK_TIMEOUT` 초과하면 미션 포기하고 종료점으로. **미션5는 0 = 제한 없음**
- 맨 처음 `PRE_FORWARD_M = 2.0` m 를 아무 판단 없이 직진한다 (도크에서 출발할 때 라이다에 잡히는 도크를 벗어나고 INS 정렬도 같이 됨)

### 미션별 핵심 동작

**미션1 항로추종 (`_task_gate`)** — 초록 왼쪽/빨강 오른쪽 게이트 통과
- 짝이 둘 다 보이면 게이트 중앙 방향에 비중 `GATE_W = 0.8`
- **한쪽만 보이면 `GATE_ONE_W = 0.0`** → m1s-m1e 직선 그대로. (2026-11-15 수정: 지나간 부표 기준으로 중앙을 추정해 왼쪽으로 나가 실패했음)
- `GATE_CORR_HALF = 99.0` → **좌표 통로 제한 꺼짐**
- 출력 `GATE_SPEED = 0.70`

**미션2 위치유지 (`_task_hold`)** — `HOLD_MODE = 'zone'`, 부표 4개 사각형 중심(`m2c`)에서 `HOLD_SEC = 6.0` 초 유지

**미션3 도킹 (`_task_dock`)** — `M3_MODE = 'color'` (새 방식) / `'old'` (좌표+섹터)
```
LOOK → SWEEP → CREEP → MEAS → LANE → FACE → GO → DEEP → HOLD → ROT → CLEAR → EXIT
정면보기 좌우둘러  조금전진  위치확정  가로이동 축정렬  진입  선미넣기 정지  회전  칸탈출  m3e
```
- 진입축 = `_dock_entry_brg()` — 도크 세 칸 좌표를 잇는 선의 **법선**. `-p dock_heading:=` 로 수동 지정 가능
- **ㄴ자 진입**: 목표를 "몇 도 몇 m"로 보고 `가로 y = d·sin(θ)`, `세로 x = d·cos(θ)` 로 쪼개 가로를 먼저 옮긴 뒤 수직으로 진입. 시뮬 가로오차 0.03 m (직접 추종은 0.52 m)
- **칸 틈 조준** (`_m3_slot`): 라이다에서 벽보다 `M3_SLOT_DEEP = 0.8` m 이상 깊은 구간을 칸으로 보고 그 가운데로 조준
- **칸막이 보험** (`_m3_ahead`): 정면 0.70 m 통로가 `M3_GUARD_FRONT = 1.6` m 안에서 막히면 구멍 쪽으로 더 꺾고, `M3_GUARD_HARD = 0.9` m 안이면 전진 0. **벽 비율 50% 넘으면 끔** (칸에 들어섰으면 간섭 안 함)
- **접안 판정**: ±90°를 10°씩 18칸으로 나눠 `M3_ENC_R = 2.0` m 안에 벽이 있는 칸이 `M3_ENC_RATIO = 0.75` 이상 → 칸 안
- 그때부터 **거리 안 보고** `M3_DEEP_SEC = 3.0` 초 전진 (라이다가 뱃머리에 있어 선미가 아직 밖이므로)
- `M3_WALL_MIN = 0.4` — 도크 판단에서는 이보다 가까운 점을 배 몸통으로 보고 별도 배열에서 제외

**미션4 탐색/선회 (`_task_orbit`)** — 지정 색 부표를 찾아 1.2바퀴 선회
- `-p orbit_at:=위도,경도` 를 주면 **색 인식을 건너뛰고** 바로 선회 (반경 `ORBIT_R_COORD = 3.0`)
- 선회 방향은 **색이 정한다**: `ROTATE_CW = {'R': True, 'G': True, 'W': False, 'K': False}` (빨강·초록 시계 / 흰색·검정 반시계)
- 실측 성능: 반경 3.0 m 로 **31초에 434°** (약 0.73 m/s)

**미션5 장애물회피 (`_task_avoid`)** — `M5_MODE = 'simple'` (새 방식) / `'old'` (입구찾기+VFH)
- 규칙 우선순위: **경계 > 전진 > 회피.** 정지하지 않는다
- m5s-m5e 선 기준 좌우 `M5_HALF = 3.0` m 를 절대 안 넘는다 (노란 경계줄은 센서에 안 보이므로 이 숫자가 전부다)
- **A\* 길잡이**: 통로를 `M5_ASTAR_CELL = 0.25` m 격자로 쪼개 끝점까지 경로를 찾고, 그 경로의 `M5_ASTAR_LOOK = 1.5` m 앞 점을 목표 방향으로. 0.5초마다 재계산 (1회 약 2 ms). 경로가 없으면 직선 목표로
- 후보 평가: 통로 방향 ±75°를 5° 간격. 4 m 뚫림 → `M5_SPEED = 0.70` / 2 m → `M5_SLOW = 0.50` / 전부 막힘 → 가장 깊이 뚫린 쪽으로 `M5_PUSH = 0.60` 으로 **밀고 간다**
- **후진 전면 금지** (`M5_BACK_SEC_P = 0.0`). 끼이면(`M5_STUCK_SEC = 5` 초간 `M5_STUCK_M = 0.5` m 못 감) 열린 쪽으로 최대 회전해서 비키며 전진. 끼인 자리는 가상 장애물로 기억
- 통과 가능 부표 간격 = `(VFH_SAFE + 0.05) × 2` = **1.0 m** (`M5_SAFE = 0.45` 기준)

---

## 10. 상수표 (전체는 소스 상단 참조)

### 공통 주행
| 상수 | 값 | 의미 |
|---|---|---|
`NAV_SPEED` | 0.55 | 좌표 이동 전진 |
`NAV_KP` | 0.9 | 방향오차 → 회전 |
`MAX_TURN` | 0.45 | 회전 명령 상한 |
`ARRIVE_R` | 1.0 | 도착 판정 반경 (GPS 정확도로 충분함을 확인) |
`TURN_RATE` | 0.08 | 0.1초당 회전 변화 상한 (좌우 급변 방지) |
`PIVOT_NEAR_R` / `ON` / `OFF` | 4.0 m / 60° / 25° | 목표 근처에서 크게 틀어지면 멈추고 제자리 회전 |
`STRAIGHT_DEADBAND_DEG` | 6.0 | 이 안이면 안 꺾고 직진 |
`GPS_TIMEOUT` | 1.0 | ⚠️ 1초만 끊겨도 전 미션 정지 (§12 참고) |

### 회피 공통
| 상수 | 값 |
|---|---|
`DANGER` | transit 0.8 / gate 0.8 / hold 1.6 / dock 0.0 / orbit 0.0 / avoid 1.5 |
`SIDE_GUARD` | 1.2 — ±110° 안 이보다 가까우면 반대쪽으로 비킴 |
`FRONT_HALF_DEG` | 70.0 |
`MIN_GAP_M` | 1.3 |
`AVOID_LIDAR_ONLY` | **True** — 회피는 라이다만. 비 오면 카메라 오탐이 심함 |
`ENTRY_USE_CAM` | True — 단, 미션5 입구 찾기는 카메라도 사용 |

> **`AVOID_LIDAR_ONLY = True` 의 근거** (시뮬 96판): 카메라를 회피에 쓰면 비 올 때 충돌 20.3/판·미션5 성공 8/24, 라이다만 쓰면 충돌 5.6·성공 24/24.

### 미션5 (`M5_*`) / 미션3 (`M3_*`) / 미션1 (`GATE_*`)
소스 73~143행, 196~210행에 전부 주석과 함께 있다. **값마다 날짜와 근거가 붙어 있으니 바꿀 때 읽을 것.**

---

## 11. ROS 파라미터 (런타임 조정)

**숫자 파라미터는 `dynamic_typing` 이라 `0` / `0.0` 아무거나 받는다** ✅ (2026-11-15 수정)

| 범주 | 파라미터 |
|---|---|
실행 범위 | `only` (미션 하나만) · `start_from` (이 미션부터) |
미션3 | `dock_color` `dock_shape` `dock_at` `dock_avoid` `dock_stop` `dock_extra` `m3_mode` `m3_first_side` `m3_lshape` `m3_use_slot` `m3_deep_sec` `m3_deep_spd` `m3_enc_r` `m3_enc_ratio` `m3_guard_front` `m3_wall_min` |
미션4 | `orbit_color` `orbit_at` `orbit_r` |
미션5 | `m5_mode` `m5_half` `m5_speed` `m5_edge_in` `m5_out_slack` `m5_turn_k` `m5_back_sec` `m5_max_sec` `m5_astar` `m5_mem_sec` `corridor` `vfh_safe` `no_entry` |
미션1 | `gate_speed` `gate_w` `gate_one_w` `gate_corridor` `gate_pass_skip` |
미션2 | `hold_sec` |
센서 | `scan_min_range` `scan_offset_deg` `scan_invert` `heading_offset_deg` `heading_source` |
기타 | `pre_forward` `turn_trim` `avoid_lidar_only` `entry_use_cam` |

---

## 12. 과거에 실제로 터진 버그 — 같은 실수 반복 금지

### ✅ 고친 것
| 증상 | 원인 | 해결 |
|---|---|---|
미션5에서 8분간 갇힘 | `_vfh` 의 `모든 방향 막힘 → 후진` 에 **시간 제한이 없었다**. 통로 밖으로 밀리면 모든 후보가 거부되며 영구 후진 | 2초 후진 → 회전 → 통로 제한 해제 → 돌아서 가기, 4단계 |
미션4 무한 후진 | `_brake()` 가 "속도 > 0.25면 후진"인데 **후진이 속도를 0.25 위로 유지**시켜 조건이 안 풀림 (자기참조) | `BRAKE_MAX_SEC = 1.5` 상한 + 미션4는 브레이크 자체를 안 함 |
도킹 정지 판정 무작동 | `DOCK_STOP_DIST` 를 `scan_min_range` 보다 **작게** 설정해서 앞벽이 라이다에서 지워졌다 | 항상 `scan_min_range` 보다 크게 |
미션3 가짜 목표 | **파란 폰툰**을 도킹 표식으로 오인 (0.7 m로 잡힘) | `DECK_BOT_RATIO = 0.35` — 화면 아래 35% 무시 |
미션1 마지막에 좌측 이탈 | 한쪽 부표만 보일 때 지나간 부표 기준 1.75 m 왼쪽을 중앙으로 추정 | `GATE_ONE_W = 0.0` |
도크 충돌 | `M3_DEEP_SPD = 0.25` 로 3초 밀어넣어 **컨트롤박스가 물리적으로 틀어지고 GPS 끊김** | `0.10` 으로 낮춤 |

### ⚠️ 남아 있는 리스크
1. **`GPS_TIMEOUT = 1.0` 이 모든 미션을 정지시킨다.** 도킹의 DEEP/HOLD/ROT/CLEAR 단계는 GPS가 필요 없는데도(시간·라이다·IMU만 씀) 멈춘다. 2026-11-15에 이 때문에 도킹이 중단됐다.
2. **미션5 끼임 사이클.** 5초 대기 → 6초 비키기를 무한 반복할 수 있고, 시간 제한을 0으로 뒀으니 자동 탈출구가 없다.
3. **`_guard` 에 히스테리시스가 없다.** 0.8 m 경계에서 `−0.25`(후진) ↔ `+0.10`(미속 전진)이 번갈아 나온다. 미션1·2·4에서 "가다 서다"로 보일 수 있다.
4. **조류에 밀리면 미션5 통로를 1 m 정도 넘는다.** 측정값: 조류 1.0 조건에서 샘플 1.2%가 3 m 밖, 최대 4.04 m. → **실제 줄 반폭 − 1.0 m** 를 `m5_half` 로 줄 것.
5. **`thruster_output` 내부를 확인하지 못했다** ❓ — Twist→PWM 변환 계수, 데드밴드, 좌우 포트 매핑.

---

## 13. 실행 명령

```bash
# 장비 노드 전부
ros2 launch ~/allinone_sensors.launch.py
# 포트가 바뀌면
ros2 launch ~/allinone_sensors.launch.py gps_port:=/dev/ttyUSB0 lidar_port:=/dev/ttyUSB1

# 확인
ros2 topic hz /scan
ros2 topic hz /smc3000/drpva
ros2 topic echo /camera/detections --once

# 전체 미션
python3 ~/kaboat_all_in_one.py --ros-args \
  -p dock_color:=B -p orbit_color:=K \
  -p orbit_at:=위도,경도 -p orbit_r:=3.5 -p m5_half:=3.0

# 미션 하나만 / 중간부터
python3 ~/kaboat_all_in_one.py --ros-args -p only:=dock -p dock_color:=B
python3 ~/kaboat_all_in_one.py --ros-args -p start_from:=gate

# 구 방식으로 되돌리기
python3 ~/kaboat_all_in_one.py --ros-args -p m3_mode:=old -p m5_mode:=old

# 진단
python3 ~/lidar_look.py --ros-args -p scan_min_range:=0.3
python3 ~/hd_check.py
python3 ~/cam_log.py          # 2초마다 사진 + 탐지 기록
python3 ~/cam_view.py         # 브라우저 http://<젯슨IP>:8080
```

### 로그 ✅
```
~/allinone_log_<날짜시간>.csv     매 주기
~/allinone_events_<날짜시간>.txt  단계 변화만
```
CSV 열: `time, t, task, phase, sub, lat, lon, heading_deg, speed, fwd, turn, cam_obstacles, gps_ok, info`

`info` 열에 그 순간의 판단 근거가 한국어로 들어있다. **디버깅은 거의 전부 이 열로 한다.**

```bash
# 특정 미션 구간만
python3 - <<'EOF'
import glob, os
f=max(glob.glob(os.path.expanduser('~/allinone_log_*.csv')), key=os.path.getmtime)
L=open(f).read().splitlines()
print(L[0])
for x in [z for z in L[1:] if ',avoid,' in z][::10]: print(x)
EOF
```

---

## 14. 대회 결과 (2026-11-15) ✅

| 미션 | 결과 |
|---|---|
출발 전진 2 m | 작동 |
미션1 항로추종 | **성공** (19초) |
미션2 위치유지 | **성공** (6초 유지 1/1) |
미션3 도킹 | 칸 안까지 진입 성공 → **도크 충돌로 종료** (선미 넣기 출력 과다 → 컨트롤박스 틀어짐 → GPS 끊김) |
미션4·5 | 미실시 |

전날 상태: 미션5에서 8분 갇힘. 하루 만에 미션1·2 성공까지 올림.

### 이전 수상 ✅
2026 스마트선박 페스티벌 자율운항보트 경진대회(동명대 주최) **동상** — 팀 "두바이쫀득쿠키팀(부산대학교)"

---

## 15. 팀·협업 구조 ✅

- 3파트: **Hull(선체) / 배선 / 프로그래밍**. 사용자는 프로그래밍 파트장 겸 전체 리더
- 팀원 코드는 `kaboat_ws/experiments/<이름>/` 에 각자 보관하고 비교 후 병합
- GitHub: `yonghwak/kaboat_ws`, `yonghwak/testautonomy_ws`

---

## 16. 다음 작업 — 2026 대학생 자율운항선박 경진대회 (VIVID BUSAN, 부산 북항)

- 팀원 4명. KABOAT와 **다른 대회**
- **미션5 로직을 그대로 쓰지 않고 주행 로직을 아예 새로 만들기로 결정** ✅
- 위 §12의 "남아 있는 리스크"와 "과거 버그" 목록은 새 로직에도 그대로 적용되는 교훈이다

---

## 17. 이 문서에서 ❓ 로 표시된 것 — 코드 작업 전 확인할 것

1. `thruster_output` (pkg `zed_mission`) 소스 — Twist→PWM 변환, 데드밴드, 좌우 포트 매핑
2. `field_config.py` 실제 내용 — 좌표값, `MISSION_TARGETS_CONFIG` 구조
3. 배터리 4개의 정확한 셀수·용량·배분
4. 선체 재료 (3D 프린팅 유지 여부)
5. RPLIDAR S3 방수 등급
6. `~/ros2_ws/src/zed_perception` 의 역할
7. 추진기 명령 **데드밴드** — `M3_DEEP_SPD = 0.10` 이 실제로 배를 움직이는지 미검증.
   확인: `ros2 topic pub --once /cmd_final geometry_msgs/msg/Twist "{linear: {x: 0.10}, angular: {z: 0.0}}"`
