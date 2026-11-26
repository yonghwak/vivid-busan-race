#!/usr/bin/env python3
"""
KABOAT 2026 - 전체 미션을 노드 하나로 순서대로 수행 (실험용 B안)

장비 노드는 따로 켠다:  smc_3000_node / sllidar(/scan) / zed + camera_node(camera/detections) / thruster_output
이 노드는 미션 판단 + 회피 + 조향을 혼자 다 하고 /cmd_final 하나만 낸다.
  -> mission_manager, arbiter, avoidance, mission_0~5 는 켜지 말 것 (/cmd_final 충돌)

순서(2025 경기규정 종합임무 순서):
  transit(m0) -> gate 항로추종(m1) -> hold 위치유지(m2) -> dock 도킹(m3) -> orbit 탐색(m4) -> avoid 장애물회피(m5)
  좌표가 None인 미션은 건너뜀. 파라미터 only:=orbit 처럼 하나만, start_from:=dock 처럼 중간부터도 가능.

좌표/목표 색·모양은 kaboat_navigation.field_config 를 그대로 읽음 (없으면 아래 FALLBACK 사용).
미션4 선회는 2026-11-08 온천천에서 검증한 GPS 선회식 + 값(radius 1.0, kp 2.0, k_r 0.8, speed 0.35) 사용.
"""
import json
import math
import time

# ======================= 설정 (현장에서 여기만 고치면 됨) =======================
# 2025 규정(PPT) 순서: 항로추종 -> 위치유지(2회) -> 도킹 -> 탐색(선회) -> 장애물회피
TASK_ORDER = ['transit', 'gate', 'hold', 'dock', 'orbit', 'avoid']
TASK_KEYS = {          # 미션별 시작/종료 좌표 키 (field_config.MISSION_TARGETS)
    'transit': ('m0s', 'm0e'),
    'gate': ('m1s', 'm1e'),
    'hold': ('m2s', 'm2e'),       # 위치유지 (부표 5 m 이내 5초, 2회)
    'dock': ('m3s', 'm3e'),       # 도킹
    'orbit': ('m4s', 'm4e'),      # 탐색 (지정 색 부표 중심 선회)
    'avoid': ('m5s', 'm5e'),      # 장애물회피 -> GOAL
}
ZONE_KEYS = {'hold': 'm2c'}  # 위치유지 구역 중심(부표 4개 사각형의 가운데) 좌표 키
HOLD_MODE = 'zone'           # 'zone' = 부표 4개 사이 구역 중심으로 들어가서 유지 (2026 대회장) / 'buoy' = 부표 근처 유지
TASK_NAME_KR = {'transit': '장소이동', 'gate': '항로추종', 'hold': '위치유지',
                'dock': '도킹', 'orbit': '탐색(선회)', 'avoid': '장애물회피'}

# 공통 이동
NAV_SPEED = 0.55          # 좌표 이동 전진 명령 (0.40 -> 0.55, 회의 결정)
NAV_KP = 0.9              # 방향오차(rad) -> 회전 명령
MAX_TURN = 0.45
ARRIVE_R = 1.0            # 도착 판정 반경(m)
SLOW_ERR_DEG = 45.0       # 방향오차가 이보다 크면 전진을 줄임
GPS_TIMEOUT = 1.0         # GPS 이만큼 끊기면 정지
PIVOT_NEAR_R = 4.0            # 목표 이 거리 안에서
PIVOT_ON_DEG = 60.0           # 방향이 이만큼 넘게 틀어지면 멈추고 제자리 회전 (회전 반경 안 목표 주위 맴돌기 방지)
PIVOT_OFF_DEG = 25.0          # 이 안으로 들어오면 다시 전진
STRAIGHT_DEADBAND_DEG = 6.0   # 목표 방향과 이 각도 안이면 꺾지 않고 직진
TURN_RATE = 0.08              # 회전 명령이 0.1초마다 바뀔 수 있는 최대량 (좌우 급변 방지)

# 회피 (라이다 gap 탐색)
DANGER = {'transit': 0.8, 'gate': 0.8, 'hold': 1.6, 'dock': 0.0, 'orbit': 0.0, 'avoid': 1.5}   # 이동 0.8 < 도착 1.0 / 위치유지 1.6 (부표 사이 접촉 줄임, 11/13)   # 이동 회피 0.8 < 도착 1.0 (도착 전에 회피로 막히지 않게, 11/13)
DOCK_GUARD_R = 0.4        # 도킹 구간 회피: 이보다 가까울 때만 비킴 (좁은 도크, 아주 가까울 때만)
DOCK_NO_AVOID = True      # 도킹 미션은 회피를 전혀 안 함 (11/14 회의: 드가면서 박아도 됨). 다시 켜려면 -p dock_avoid:=true
DOCK_TURN_SPEED = 0.5     # 칸 안에서 제자리 회전 세기
AVOID_SPEED = 0.22
CRAWL_SPEED = 0.12
MIN_GAP_M = 1.3           # 통과할 빈 공간 최소 폭(m) - 선폭 0.6 m + 여유
SIDE_GUARD = 1.2          # 옆·앞 어디든 이보다 가까우면 반대쪽으로 비킴 (파도·조류로 옆으로 밀리는 것 대비)
FRONT_HALF_DEG = 70.0     # 회피 판단에 쓰는 전방 범위(±)

# 카메라 장애물 (라이다가 못 보는 낮은 부표·누운 파이프·줄 부표 대비)
CAM_OBS_TASKS = {'avoid'}          # 카메라 탐지를 장애물로 쓰는 미션 (게이트에선 쓰면 게이트 자체를 피해버림)
AVOID_LIDAR_ONLY = True            # 회피(비키기 + gap 찾기 + VFH)는 라이다만 사용. 카메라·깊이 부표는 회피 판단에 안 씀 (11/14)
ENTRY_USE_CAM = True               # 단, 미션5 입구(흰 부표 틈) 찾기에는 카메라·깊이 부표를 계속 사용 (흰 부표는 라이다에 거의 안 보임)
CAM_OBS_SIZE = {'R': 0.7, 'W': 0.3, 'Y': 0.15, 'O': 0.3, 'G': 0.3, 'B': 0.3}    # 색별 장애물 반폭(m) - 빨강=누운 파이프
CAM_OBS_MAX = 10.0                 # 이 거리 안 탐지만 장애물로
WALL_SEG_SIZE = 0.3                # 빨강 벽을 이 간격(m)의 점들로 채워 선분 전체를 막음
CAM_MEM_SEC = 10.0                 # 화면에서 사라져도 이 시간 동안 위치 기억 (옆으로 스치는 것 방지)
AVOID_CORRIDOR_HALF = 4.5          # 장애물 통로 반폭(m) (11/13 회의: 4.5)
AVOID_XTE_K = 0.8                  # 통로 중심선으로 끌어당기는 세기 (0.5 -> 0.8: 가운데 유지, 11/13)
NO_ENTRY = True                    # 입구(흰 부표 틈) 찾기를 건너뛰고 m5s -> m5e 로 바로 가며 회피 (11/14 회의: 가짜 입구 오판으로 8분 갇힘). 다시 켜려면 -p no_entry:=false
# ---- 미션5 단순 전진형 (11/14 회의안) ----
# 규칙: 경계 > 전진 > 회피. 정지 없음. 후진은 '끼임'일 때만.
M5_MODE = 'simple'        # 'simple' = 새 방식 / 'old' = 예전 입구찾기+VFH 방식. -p m5_mode:=old
M5_HALF = 3.0             # 통로 반폭(m): m5s-m5e 선에서 좌우 이 거리를 절대 안 넘음. -p m5_half:=
M5_EDGE_IN = 0.3          # 경계에서 이 거리 안이면 '바깥으로 가는 방향'은 후보에서 뺌 (0.8 -> 0.3, 11/15: 경계 앞 최대회전 5.9%->1.8%). -p m5_edge_in:=
M5_OUT_SLACK = 0.3        # 경계를 이만큼 넘을 때까지는 '복귀 모드'로 안 들어감 - 움직임을 부드럽게 (11/15). -p m5_out_slack:=
M5_BACK_SEC_P = 0.0       # 끼임 탈출 후진 시간. 0 = 후진 없이 바로 열린 쪽으로 틀어 비킴 (11/15 회의: 미션5 후진 전면 금지). -p m5_back_sec:=2.0
M5_SPEED = 0.70           # 길이 뚫렸을 때 전진 출력 (세게). -p m5_speed:=
M5_SLOW = 0.50            # 장애물 근처/많이 꺾을 때 출력 (그래도 안 멈춤)
M5_PUSH = 0.60            # 틈이 전혀 없을 때 밀고 들어가는 출력
M5_LOOK = 4.0             # 경로 후보 길이(m)
M5_NEAR = 2.0             # 이 거리 안에 장애물이 경로에 걸리면 감속
M5_SAFE = 0.45            # 경로-장애물 최소 옆 간격(m) = 선체 반폭 0.3 + 여유
M5_XTE_K = 0.5            # 통로 중심선으로 끌어당기는 세기
M5_TURN_K = 1.2           # 경로 각(rad) -> 회전 명령 (1.4 -> 1.2, 11/15). -p m5_turn_k:=
M5_STUCK_SEC = 5.0        # 전진 명령 중 이 시간 동안
M5_STUCK_M = 0.5          # 이 거리도 못 움직이면 '끼임'
M5_BACK_SEC = 2.0         # 끼임 탈출: 후진 시간
M5_BACK_SPD = -0.40       # 끼임 탈출: 후진 출력
M5_DODGE_M = 1.5          # 후진 뒤 한쪽으로 이만큼 옆으로 비켜서 전진
M5_DODGE_SEC = 6.0        # 비키기 최대 시간
M5_SAME_R = 2.0           # 이전 끼임 위치와 이 거리 안이면 '같은 자리' -> 지난번 반대쪽
M5_ASTAR = True           # [동료2안] A* 경로를 '목표 방향 길잡이'로 사용 (회피/밀기/끼임은 기존 로직)
M5_ASTAR_CELL = 0.25      #   격자 크기(m)
M5_ASTAR_BLOCK = 0.55     #   장애물에서 이 거리 안 격자는 막힘 (선체 반폭 0.3 + 여유)
M5_ASTAR_SOFT = 1.2       #   이 거리 안은 감점 (가까울수록 큼)
M5_ASTAR_LOOK = 1.5       #   경로상 이 거리 앞 점을 목표 방향으로
M5_MEM_SEC = 0.0          # [동료2안] 라이다 점 기억 시간(초). 0 = 끔(기본). -p m5_mem_sec:=3.0
M5_BACK_MAX = 3           # 같은 자리에서 이 횟수 넘게 끼이면 그 뒤로는 후진 없이 옆으로 비키며 밀기만
M5_LOOK2 = 2.0            # 4 m로 뚫린 길 없으면 2 m로 한 번 더 보고, 그래도 없을 때만 밀고 감
M5_CLEAR_W = 0.6          # 옆 여유 좁으면 감점 -> 같은 '뚫린 길' 중 넓은 쪽 선호
M5_CLEAR_REF = 1.5
M5_VOBS_AHEAD = 0.8       # 끼인 자리 = 가상 장애물. 뱃머리 앞 이 거리에 찍음
M5_VOBS_R = 0.4           # 가상 장애물 반경(m)

# ---- 미션3 색 기반 ㄴ자 도킹 (11/14 회의안) ----
M3_MODE = 'color'         # 'color' = 새 방식 / 'old' = 예전 좌표+섹터 방식. -p m3_mode:=old
M3_WALL_MIN = 0.4         # 도크 판단에서 이보다 가까운 라이다 점은 배 몸통으로 보고 무시
M3_BOAT_HALF = 0.35       # 선체 반폭 + 여유 (정면 통로 폭 판정)
M3_LOOK_SEC = 6.0         # 정면에서 색을 찾아보는 시간
M3_SWEEP_DEG = 60.0       # 좌우로 둘러볼 각도
M3_FIND_TURN = 0.40       # 둘러볼 때 제자리 회전 출력
M3_CREEP_SEC = 6.0        # 못 찾으면 조금 전진하는 시간
M3_CREEP_SPD = 0.22
M3_TRIES = 3              # 보기/둘러보기/조금전진 반복 횟수
M3_FIRST_SIDE = 'right'   # 먼저 둘러볼 쪽 (right / left). -p m3_first_side:=
M3_LSHAPE = True          # ㄴ자 진입 사용. -p m3_lshape:=false 면 목표 직접 추종
M3_MEAS_SEC = 1.5         # 목표 절대 위치를 확정하려고 읽는 시간
M3_MEAS_MIN = 3           # 그동안 거리값이 이만큼은 들어와야 ㄴ자를 쓴다
M3_LANE_MIN = 0.8         # 가로 거리가 이보다 작으면 가로 이동 건너뜀
M3_LANE_SPD = 0.30        # 가로 이동 출력 (정확도 우선)
M3_LANE_R = 0.7           # 모서리 도착 반경
M3_FACE_TOL = 6.0         # 진입축 정렬 허용 각도
M3_ALIGN_TOL = 8.0        # 목표를 정면으로 본다고 인정하는 각도
M3_SP_FAR, M3_SP_MID, M3_SP_NEAR = 0.35, 0.28, 0.22
M3_TRACK_KP, M3_TRACK_MAX = 1.1, 0.30
M3_USE_SLOT = True        # 라이다로 칸 틈을 찾아 조준 보정
M3_SLOT_DEEP = 0.8        # 도크 벽보다 이만큼 더 먼 방향을 '칸 안쪽'으로 본다
M3_SLOT_MIN_DEG = 10.0    # 칸으로 인정할 최소 폭
M3_SLOT_LOOK = 8.0        # 벽이 이 거리 안일 때만 칸 찾기를 쓴다
M3_GUARD_FRONT = 1.6      # 정면 통로가 이 거리 안에서 막히면 칸 구멍 쪽으로 돌림 (칸막이 보험)
M3_GUARD_HARD = 0.9       # 이보다 가까우면 전진 멈추고 제자리 회전
M3_GUARD_TURN = 0.50
M3_ENC_R = 2.0            # 이 거리 안이면 '벽'
M3_ENC_RATIO = 0.75       # +-90도 18칸 중 이 비율 이상이 벽이면 '칸 안에 갇힘'
M3_DEEP_SEC = 3.0         # 갇힌 뒤 더 전진하는 시간 (선미 넣기). -p m3_deep_sec:=
M3_DEEP_SPD = 0.10        # 그때 전진 출력 (0.25 -> 0.10, 11/15: 0.25로 도크에 쾅 박아 컨트롤박스가 틀어짐). -p m3_deep_spd:=
M3_HOLD_SEC = 3.0         # 접안 정지 유지
M3_ROT_TOL = 10.0         # 칸 밖 방향 정렬 허용 각도
M3_ROT_MAX = 25.0
M3_CLEAR_MAX = 10.0       # 칸 탈출 최대 시간
M3_WALL_KP, M3_WALL_MAX, M3_WALL_SEE = 0.25, 0.12, 1.8   # 칸 중앙 유지
M3_VIEW_DEG = 75.0        # 카메라에서 이 각도 안의 탐지만 목표로 인정

NOGAP_TURN_SEC = 5.0               # 틈을 못 찾는 상태가 이만큼 이어지면 통로 제한 무시하고 넓은 쪽으로 '돌아서 감' (11/14)
NOGAP_SPEED = 0.18
VFH_FREE_SEC = 4.0                 # 미션5: 통로 안에 길이 없는 상태가 이만큼 이어지면 통로 제한을 버리고 장애물만 피해 돌아서 감 (11/14)
VFH_BACK_SEC = 2.0                 # 그래도 모든 방향 막혔으면 이 시간만 후진 (전엔 무한 후진이었음)
VFH_TURN_SEC = 3.0                 # 그 다음 넓은 쪽으로 제자리 회전하는 시간
ENTRY_PRE = 3.0                    # 미션5: m5s 바깥 3 m에서 멈추고 입구를 찾음. m5s로 바로 가려면 0.0 (시뮬: 0이면 입구가 옆으로 어긋났을 때 4/8, 3이면 7/8)
ENTRY_LOOK = 8.0                   # 입구 찾기: 진행 방향 앞으로 이 거리 안의 장애물(라이다+카메라)로 틈을 찾음
ENTRY_MIN_GAP = 1.6                # 부표 가운데끼리 이 간격 이상이어야 입구 (배 폭 0.6 + 부표 + 여유)
ENTRY_SEARCH_MAX = 7.0             # 입구가 안 보이면 진행 방향으로 이만큼 천천히 가며 찾다가, 끝나면 그냥 미션 시작
ENTRY_SPEED = 0.28
ENTRY_WAIT_SEC = 4.0               # 입구 바깥에서 멈춰서 먼저 보는 시간 (카메라 기억이 쌓이게)
ENTRY_GAP_EXPECT = 2.5           # 실제 입구 폭(흰 부표 두 개 사이) 대략값
ENTRY_MAX_GAP = 4.5                # 이보다 넓은 틈은 입구가 아님 (부표 사이가 아니라 빈 공간)
VFH_LOOK = 3.0                     # 후보 경로 길이(m)
VFH_FAR = 5.5                      # 이 거리까지 막힌 경로는 막다른 길로 보고 벌점
VFH_FAR_W = 0.0                    # 막다른 길 벌점 크기
VFH_EDGE = 0.4                     # 통로 경계(줄)에서 이만큼 안쪽까지만 사용
VFH_SAFE = 0.45                    # 경로와 장애물 사이 최소 간격(m) = 선체 반폭 0.3 + 여유 0.15 (0.6 -> 0.45, 11/14 현장: 부표 간격이 배 두 대 겨우 = 1.0~1.2 m). 통과 가능 간격 = (이 값 + 0.05) x 2. -p vfh_safe:= 로 조정
VFH_PIVOT_DEG = 25.0               # 이보다 크게 꺾어야 하면 '멈춤 -> 제자리 회전 -> 직진'

# 시간 제한 / 대체 동작
TASK_TIMEOUT = {'gate': 120, 'hold': 90, 'dock': 110, 'orbit': 100, 'avoid': 0}      # 초. 넘으면 다음 미션으로. 0 = 제한 없음
#   미션5는 마지막이라 제한 없음 (11/15 회의). 켜려면 -p m5_max_sec:=200
PRE_FORWARD_M = 2.0               # 미션 시작 전 그냥 직진할 거리(m). 0 = 끔 (-p pre_forward:=0). 도크에서 출발할 때 라이다에 잡히는 도크를 먼저 벗어나고 INS 정렬도 같이 됨 (11/14)
PRE_FORWARD_SPEED = 0.35          # 그때 전진 명령
PRE_FORWARD_SEC = 15.0            # GPS로 거리를 못 재면 이 시간까지만 직진
PRE_FORWARD_CLEAR = 1.5           # 앞 이 거리 안에 라이다 점이 있으면 전진 중단하고 바로 미션 시작 (박는 것 방지)
ALIGN_DRIVE_SEC = 15.0             # GPS 데이터는 오는데 정렬(INS) 전이면: 앞이 비었을 때만 이 시간까지 저속 직진해서 정렬 돕기 (11/13)
ALIGN_DRIVE_SPEED = 0.35
ALIGN_FRONT_CLEAR = 2.0            # 앞 이 거리 안에 라이다 점 있으면 직진 안 함
GO_START_MAX = 75.0                # 시작점까지 이만큼 걸려도 못 가면 그 자리에서 미션 시작 (먼 좌표·막힘 대비)
DOCK_APPROACH_MAX = 25.0           # 진입선 접근이 이보다 오래 걸리면 그냥 직선 진입으로 넘어감
DOCK_SEARCH_SEC = 30.0             # 이만큼 못 찾으면 모양 무시하고 색만으로
DOCK_GIVEUP_SEC = 60.0             # 이만큼 못 찾으면 도킹 포기하고 m3e로
DOCK_VERIFY_SEC = 3.0              # 진입선에서 목표가 정면인지 재확인하는 시간
DOCK_INLINE_MAX = 30.0             # 정면 진입이 이 시간 안에 안 끝나면 접안한 걸로 치고 후진 이탈
BRAKE_SPD = 0.25                   # 제자리에서 볼 때 이보다 빠르면 먼저 후진 브레이크
BRAKE_MAX_SEC = 1.5                # 그 후진 브레이크 최대 시간 (11/14: 후진이 속도를 유지시켜 조건이 안 풀리고 무한 후진하던 버그)
ORBIT_BRAKE = False                # 미션4 탐색 시작할 때 후진 브레이크 안 함 - 바로 제자리 회전으로 둘러봄 (11/14 회의)
STUCK_BACK_SEC = 1.0               # 멈춤 감지 탈출: 후진하는 시간 (2.0 -> 1.0). 미션4에서는 후진 없이 회전만
ORBIT_SEARCH_SEC = 50.0            # 탐색 부표 못 찾으면 m4e로 (둘러보기 + 앞으로 나가며 찾기 + 다시 둘러보기 전체)
ORBIT_LOOK_SEC = 10.0              # m4s 도착 후 먼저 제자리에서 둘러보는 시간
ORBIT_ADV_MAX = 8.0                # 그래도 못 찾으면 들어온 방향으로 이만큼 앞으로 나가며 찾기 (11/13: 초록이 약 10 m 앞)
ORBIT_ADV_SPEED = 0.30             # 앞으로 나가며 찾을 때 속도
SLOW_EXIT_TASKS = {'hold', 'orbit'}   # 부표 사이·주변에서 종료점으로 나갈 때 처음엔 천천히 (11/13 시뮬: 나가면서 부표 접촉)
EXIT_SLOW_M = 4.0
EXIT_SLOW_SPEED = 0.25
STUCK_SEC = 25.0                   # 이 시간 동안 목표에 0.7 m도 못 가까워지면 탈출 동작

# 항로추종(게이트)
GATE_LEFT, GATE_RIGHT = 'G', 'R'   # 2026 대회장: 왼쪽 초록 / 오른쪽 빨강
GATE_W = 0.8              # 게이트 중앙 방향 비중 (나머지는 종료점 방향)
GATE_WIDTH = 3.5          # 초록-빨강 부표 간격(m). 한쪽만 보여도 이걸로 가운데를 추정
GATE_CORR_HALF = 99.0     # 미션1 좌표 통로 제한: 꺼둠(99). 시뮬에서 찍은 선이 1 m만 어긋나도 줄 밖 12/36판으로 악화. 켜려면 2.0
GATE_BUOY_CLEAR = 0.6     # 미션1: 빨강은 배 오른쪽, 초록은 왼쪽으로 최소 이만큼 떨어져 있어야 함
GATE_SIDE_CLEAR = 0.7     # 미션1: 라이다로 본 좌우 물체와 최소 옆 간격
GATE_LOCK_DEG = -1.0   # 직진 잠금 끔 (11/13 회의: 시뮬에서 잠금 없음 43/45 vs 잠금 31/45). 다시 켜려면 20.0
GATE_ONE_W = 0.0          # 한쪽 부표만 보일 때 게이트 방향 비중. 0 = m1s-m1e 직선 그대로 (11/15 회의: 부표가 직선상 배치라 추정 중앙을 믿지 않음)
GATE_SPEED = 0.70         # 미션1 전진 출력 (NAV_SPEED 0.55 -> 0.70, 11/15 회의: 빠르게 통과). -p gate_speed:=
GATE_PASS_SKIP = 0.0      # 부표가 이 거리 안이면 색 가드(빨강 오른쪽/초록 왼쪽 밀어내기)를 건너뜀 = 통과 중엔 안 밀어냄. 0 = 끔. -p gate_pass_skip:=1.5
GATE_LOCK_W = 0.3         # 직진 모드에서 '처음 게이트 방향' 비중 (나머지 0.7은 m1e 방향) - 평행 통로 중심 유지
DEPTH_GATE = True         # 색 게이트가 안 보이면 ZED 깊이로 찾은 부표(depth/buoys) 두 개 사이로 통과
DEPTH_FRONT_DEG = 50.0    # 깊이 부표 중 이 각도 안의 것만 게이트 후보로
DEPTH_OBS = True          # 장애물 미션에서 깊이 부표(depth/buoys)도 장애물로 사용 (색을 못 보는 흰 부표 대비). depth_buoys.py 가 켜져 있을 때만 동작
DEPTH_OBS_SIZE = 0.3      # 깊이 부표 장애물 반폭(m)
GATE_CONE_DEG = 60.0

# 위치유지
HOLD_COUNTS = {'hold': 2}         # buoy 모드: 2025 규정 부표 5 m 이내 5초 유지, 2회 (zone 모드는 1회)
ZONE_ARRIVE_R = 1.0               # zone 모드: 구역 중심에서 이 거리 안이면 도착
HOLD_SEARCH_R = 10.0      # 이 안의 부표를 대상으로
HOLD_ENTER_R = 2.0        # 부표에서 이 거리면 앵커 고정 (규정 5 m 이내 + 호핑투어 직경 5 m 구역 안)
HOLD_SEC = 6.0            # 책자 3초 / 2025 규정 5초 -> 둘 다 만족하게 6초
HOLD_DEADBAND = 1.0
ZONE_R = 2.3              # 호핑투어 구역 반경(2.5 m) - 여유
HOLD_PUSH_F = 0.20
HOLD_PUSH_B = 0.15
SAME_BUOY_R = 3.0         # 이미 유지한 부표와 이 거리 이내면 다른 부표로 안 봄
STRUCT_EXCLUDE_R = 4.0    # 도크 등 지나온 구조물 반경(m) - 색이 같아도 이 안은 새 목표 후보에서 제외

# 도킹
DOCK_CONFIRM_WIN = 10
DOCK_CONFIRM_CNT = 4
DOCK_SECTOR_RAD = 0.2     # 평균 각도로 좌/중/우 판정
DOCK_NEAR_R = 3.5         # 도크 좌표를 알면: 도크 칸 좌표에서 이 거리 안의 표식만 도크로 인정 (다른 미션 부표 무시)
DOCK_MATCH = 'color'      # 'color' = 색만으로 목표 판단 (대회장 표식은 색-모양 짝이 고정: B=네모, G=원, R=세모)
                          # 'both'  = 색+모양 둘 다 맞아야 함
DOCK_APPROACH_SPEED = 0.28   # 0.18은 너무 느려서 파도에 밀림
DOCK_ARRIVE_R = 1.0          # 진입선 도착 판정 (0.6은 파도 때문에 못 들어감)
DOCK_MARK_STOP = 0.6         # 카메라로 본 목표 표식이 이 거리 안이면 접안으로 봄 (0.8 -> 0.6: 칸 안으로 더 깊이, 11/14)
DOCK_ENTRY_OFFSET = 2.5   # 진입선: 목표 칸 앞 이만큼에서부터 정면 방향으로 똑바로 직진 시작
DOCK_STOP_DIST = 0.40     # 라이다 기준(배 중앙~벽) 이 거리면 정지 (0.55 -> 0.40: 더 깊이, 11/14 회의). -p dock_stop:= 로 조정
DOCK_MARK_TO_ENTRY = 3.5    # 목표 표식(뒷벽)에서 바깥으로 이만큼 = 진입선 (칸 깊이 2 m + 입구 앞 1.5 m)
DOCK_REAIM_MAX = 2.5       # 표식으로 잡은 진입선이 좌표 진입선과 이보다 멀면 무시 (오인식 방지)
DOCK_EXTRA_MAX = 2.6      # 안전장치: 칸 좌표를 지나 이만큼 더 가도 안 멈췄으면 정지 (2.0 -> 2.6: 헤딩 방향으로 더 들어가게, 11/14). -p dock_extra:= 로 조정
DOCK_SIDE_MAX = 1.2       # 라이다로 배 왼쪽·오른쪽 이 거리 안에 벽이 둘 다 보이면 '칸 안'
DOCK_DEEP_FRONT = 0.6     # 칸 안 + 앞 벽이 이 거리 안이면 '깊숙이 들어감' -> 정지 (0.8 -> 0.6, 11/14)
DOCK_HOLD_SEC = 2.0       # 칸 안에서 잠깐 정지 (접안 인정용)
DOCK_BACK_CLEAR = 3.0     # 도크 입구 밖으로 이만큼 후진해서 빠져나온 뒤 방향 전환
DOCK_BACK_MAX_SEC = 10.0  # 혹시 못 빠져나와도 이 시간이면 강제로 다음 단계
DOCK_EXIT_DANGER = 1.3    # 도크를 빠져나온 뒤부터는 이 거리 안 물체(기둥 등) 회피

# 탐색(선회) - 온천천 검증값
ORBIT_R = 2.0   # 색으로 찾았을 때 선회 반경 (11/13 회의)
ORBIT_R_COORD = 3.0       # 부표 좌표를 미리 찍어서 돌 때의 반경 (2.5 -> 3.0: 영상으로 찍은 좌표가 어긋나도 크게 돌아 인정받게, 11/14). -p orbit_r:= 로 조정
ORBIT_SPEED = 0.45              # 0.35 -> 0.45 (11/14 회의: 반경 크게 도니 출력 올려 제한시간 안에)
ORBIT_APPROACH_SPEED = 0.50     # 0.40 -> 0.50 (11/14)
ORBIT_KP = 2.0
ORBIT_KR = 0.8
ORBIT_RING_TOL = 1.5
ORBIT_LAPS = 1.2          # 규정 360도 + 여유
ORBIT_CONFIRM = 5         # 연속 프레임
ORBIT_SAMPLES = 8         # 부표 좌표 추정 평균 개수
ORBIT_MIN_CLEAR = 0.8     # 라이다로 이보다 가까우면 바깥으로 비킴
ROTATE_CW = {'R': True, 'G': True, 'W': False, 'K': False}   # 2026 대회장: 흰색 대신 검정(K) - 반시계
SEARCH_TURN = 0.25        # 목표가 안 보일 때 제자리 탐색 회전

FIELD_CONFIG_PATH = '~/testautonomy_ws/src/kaboat_navigation/kaboat_navigation/field_config.py'   # 좌표 파일 (one_point / 자동 반영이 고치는 그 파일)
FALLBACK_TARGETS = {k: None for v in list(TASK_KEYS.values()) + [tuple(ZONE_KEYS.values())] for k in v}
FALLBACK_DOCK = {'left': None, 'center': None, 'right': None}
FALLBACK_CFG = {'mission_3': {'color': 'R', 'shape': 'triangle'}, 'mission_4': {'color': 'R'}}

R_EARTH = 6371000.0


# ======================= 기하 함수 =======================
def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def haversine(lat1, lon1, lat2, lon2):
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dp, dl = p2 - p1, math.radians(lon2 - lon1)
    a = math.sin(dp / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
    return 2 * R_EARTH * math.atan2(math.sqrt(a), math.sqrt(1 - a))


def bearing(lat1, lon1, lat2, lon2):
    """1->2 방위각(rad, 북 기준 시계방향)."""
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dl = math.radians(lon2 - lon1)
    y = math.sin(dl) * math.cos(p2)
    x = math.cos(p1) * math.sin(p2) - math.sin(p1) * math.cos(p2) * math.cos(dl)
    return math.atan2(y, x)


def project(lat, lon, brg, dist):
    """좌표에서 방위 brg(rad) 방향으로 dist(m) 떨어진 좌표."""
    p1, l1, d = math.radians(lat), math.radians(lon), dist / R_EARTH
    p2 = math.asin(math.sin(p1) * math.cos(d) + math.cos(p1) * math.sin(d) * math.cos(brg))
    l2 = l1 + math.atan2(math.sin(brg) * math.sin(d) * math.cos(p1), math.cos(d) - math.sin(p1) * math.sin(p2))
    return math.degrees(p2), math.degrees(l2)


def orbit_cmd(d, beta, psi, radius, cw, speed, kp, k_r, max_turn):
    """온천천 검증 선회식. 멀면 중심 쪽, 가까우면 접선 방향으로 돌며 반경 유지."""
    off = math.pi / 2 - math.atan(k_r * (d - radius))
    psi_d = beta - off if cw else beta + off
    e = wrap(psi_d - psi)
    turn = max(-max_turn, min(max_turn, -kp * e))
    fwd = speed if abs(e) < math.radians(45) else speed * 0.4
    return fwd, turn, e


# ======================= 판단 (ROS와 분리 - 시뮬로도 검증 가능) =======================
def gate_aim(dets, width=3.5, left='G', right='R', cone_deg=60.0):
    """게이트 조준: 초록=왼쪽, 빨강=오른쪽, 두 부표 간격 width(m)를 이용.
    둘 다 보이면 간격이 width ±1.5 m 인 짝의 가운데, 한쪽만 보이면 반대쪽을 width 만큼 떨어져 있다고 보고 가운데를 추정.
    반환: (모드, 카메라 조준각[왼쪽+], 왼쪽부표, 오른쪽부표)  모드 = pair / green / red / none"""
    def xy(d):
        r = d.get('distance')
        if not r or r <= 0 or r > 40:
            return None
        a = d.get('angle', 0.0)
        return r * math.cos(a), r * math.sin(a)          # x 앞, y 왼쪽
    cone = math.radians(cone_deg)
    L = [(d, xy(d)) for d in dets if d.get('color') == left and abs(d.get('angle', 0)) <= cone]
    R_ = [(d, xy(d)) for d in dets if d.get('color') == right and abs(d.get('angle', 0)) <= cone]
    L = [(d, p) for d, p in L if p and p[0] > 0.3]
    R_ = [(d, p) for d, p in R_ if p and p[0] > 0.3]
    best = None
    for dl, pl in L:
        for dr, pr in R_:
            sep = math.hypot(pl[0] - pr[0], pl[1] - pr[1])
            if pl[1] > pr[1] and abs(sep - width) <= 1.5 and abs(pl[0] - pr[0]) < 3.0:
                score = (pl[0] + pr[0]) / 2
                if best is None or score < best[0]:
                    best = (score, dl, dr, ((pl[0] + pr[0]) / 2, (pl[1] + pr[1]) / 2))
    if best:
        _, dl, dr, m = best
        return 'pair', math.atan2(m[1], m[0]), dl, dr
    if L:                                                  # 초록만: 오른쪽으로 width/2 떨어진 곳이 가운데
        dl, pl = min(L, key=lambda z: z[1][0])
        return 'green', math.atan2(pl[1] - width / 2, pl[0]), dl, None
    if R_:                                                 # 빨강만: 왼쪽으로 width/2 떨어진 곳이 가운데
        dr, pr = min(R_, key=lambda z: z[1][0])
        return 'red', math.atan2(pr[1] + width / 2, pr[0]), None, dr
    return 'none', None, None, None


class Brain:
    def __init__(self, targets, dock_sectors, cfg, order, log=print):
        self.T = targets
        self.dock_sectors = dock_sectors
        self.dock_color = cfg.get('mission_3', {}).get('color', 'R')
        self.dock_shape = cfg.get('mission_3', {}).get('shape', 'triangle')
        self.orbit_color = cfg.get('mission_4', {}).get('color', 'R')
        self.log = log
        self.order = [t for t in order if self._has_coords(t)]
        for t in order:
            if t not in self.order:
                self.log(f'[{TASK_NAME_KR[t]}] 좌표 없음 -> 건너뜀')
        self.idx = 0
        self.visited_structures = []   # 도킹 등으로 가까이 간 구조물 위치 - 다른 미션 목표 탐색에서 제외
        self.orbit_at = None           # 지정 시 (lat, lon) - 탐색 부표 좌표를 직접 줌 (색 인식 생략)
        self.dock_at = ''              # 지정 시 'left'/'center'/'right' - 도킹 칸을 직접 줌 (카메라 판단 생략)
        self.dock_heading = None       # 지정 시 도크 진입 방향(rad, 북 0 시계+). 없으면 도크 칸 좌표로 계산
        self.cam_mem = []              # 카메라 장애물 기억 [lat, lon, 반폭, 마지막으로 본 시각]
        self.pf = {'t0': None, 'p0': None, 'done': PRE_FORWARD_M <= 0}   # 출발 전진 상태
        self.bins = None               # 5도 칸 최소거리 (미션3 도크 판단용)
        self.nogap = None              # 회피 틈을 못 찾기 시작한 시각
        self.novfh = None              # 미션5 경로를 못 찾기 시작한 시각
        self._t_brake0 = None          # 후진 브레이크 시작 시각
        self.t_now = 0.0
        self.wd = {'best': 1e9, 't': 0.0, 'esc': 0.0}
        self.lat = self.lon = self.psi = None
        self.t_gps = -1e9
        self.scan = None            # (angles_rad_list(왼쪽+), ranges)
        self.t_scan = -1e9
        self.dets = []
        self.t_dets = -1e9
        self.dbuoys = []
        self.t_db = -1e9
        self.finished = len(self.order) == 0
        self._enter_task(0.0)

    # ---------- 입력 ----------
    def set_gps(self, t, lat, lon, psi, spd=None):
        """spd: GPS가 직접 주는 속도(m/s, DRPVA ve·vn). 위치 차분은 노이즈가 커서 안 씀."""
        if spd is not None:
            self.spd = 0.6 * getattr(self, 'spd', 0.0) + 0.4 * spd
        self.lat, self.lon, self.psi, self.t_gps = lat, lon, psi, t

    def set_scan(self, t, angles, ranges):
        self.scan, self.t_scan = (angles, ranges), t
        b = [None] * 72                               # 5도 칸마다 최소거리 (미션3 도크 판단용, 매 주기 전체 재훑기 방지)
        for a, r in zip(angles, ranges):
            if r > 0.05:
                k = int((math.degrees(a) + 180.0) / 5.0)
                k = 0 if k < 0 else (71 if k > 71 else k)
                if b[k] is None or r < b[k]:
                    b[k] = r
        self.bins = b

    def set_dets(self, t, dets):
        self.dets, self.t_dets = dets, t

    def set_depth_buoys(self, t, buoys):
        self.dbuoys, self.t_db = buoys, t

    # ---------- 공통 ----------
    def _has_coords(self, task):
        s, e = TASK_KEYS[task]
        return self.T.get(s) is not None and self.T.get(e) is not None

    @property
    def task(self):
        return self.order[self.idx] if not self.finished else 'finished'

    def _enter_task(self, t):
        if self.finished:
            return
        self.phase = 'GO_START'
        self.pt = {}            # 미션별 임시 상태
        self.t_phase = t
        self.wd = {'best': 1e9, 't': t, 'esc': 0.0}
        self.log(f'===== 미션 시작: {TASK_NAME_KR[self.task]} ({self.idx + 1}/{len(self.order)}) =====')

    def _next_task(self, t):
        self.log(f'===== 미션 완료: {TASK_NAME_KR[self.task]} =====')
        self.idx += 1
        if self.idx >= len(self.order):
            self.finished = True
            self.log('★★★ 전체 미션 완료 - 정지 ★★★')
        else:
            self._enter_task(t)

    def _set_phase(self, t, p):
        self.phase, self.t_phase = p, t
        self.wd = {'best': 1e9, 't': t, 'esc': 0.0}
        self.log(f'[{TASK_NAME_KR[self.task]}] -> {p}')

    def _dist_brg(self, pt):
        return haversine(self.lat, self.lon, *pt), bearing(self.lat, self.lon, *pt)

    def _steer_to(self, brg, speed):
        e = wrap(brg - self.psi)                       # 양수 = 오른쪽
        if abs(e) < math.radians(STRAIGHT_DEADBAND_DEG):   # 거의 맞으면 꺾지 않고 직진 (지그재그 방지)
            e = 0.0
        turn = max(-MAX_TURN, min(MAX_TURN, -NAV_KP * e))
        fwd = speed if abs(e) < math.radians(SLOW_ERR_DEG) else speed * 0.7
        return fwd, turn

    def _goto(self, pt, speed=NAV_SPEED, radius=ARRIVE_R):
        d, brg = self._dist_brg(pt)
        if d <= radius:
            self._pivot = False
            return True, (0.0, 0.0), d
        e = wrap(brg - self.psi)
        if d < PIVOT_NEAR_R and (abs(e) > math.radians(PIVOT_ON_DEG) or (getattr(self, '_pivot', False) and abs(e) > math.radians(PIVOT_OFF_DEG))):
            self._pivot = True                                      # 가까운데 많이 틀어짐: 전진 멈추고 그 자리에서 방향부터 맞춤
            mag = max(0.35, min(MAX_TURN, abs(NAV_KP * e)))
            return False, (0.0, -math.copysign(mag, e)), d
        self._pivot = False
        return False, self._steer_to(brg, speed), d

    def _cam_obstacles(self):
        """카메라 탐지를 GPS 좌표로 기억해 두고, 현재 배 기준 (각도, 거리) 점들로 돌려줌."""
        t = self.t_now

        def remember(angle, dist, size):
            if not (0.3 < dist < CAM_OBS_MAX):
                return
            lat, lon = project(self.lat, self.lon, wrap(self.psi - angle), dist)
            for m in self.cam_mem:
                if haversine(lat, lon, m[0], m[1]) < max(0.8, size):
                    m[0], m[1] = (m[0] + lat) / 2, (m[1] + lon) / 2
                    m[2], m[3] = max(m[2], size), t
                    return
            self.cam_mem.append([lat, lon, size, t])

        if t - self.t_dets < 0.5:                         # 카메라 색 탐지
            for d in self.dets:
                dist = d.get('distance') or 0.0
                if d.get('kind') == 'wall' and 'angle_left' in d and 'angle_right' in d and dist > 0.3:
                    aL, aR = d['angle_left'], d['angle_right']       # 벽: 양 끝 각도 사이를 점으로 채움
                    span = dist * abs(wrap(aL - aR))
                    npt = max(2, int(span / WALL_SEG_SIZE) + 1)
                    for i in range(npt + 1):
                        ang = aL + (aR - aL) * i / npt
                        lat, lon = project(self.lat, self.lon, wrap(self.psi - ang), dist)
                        for m in self.cam_mem:
                            if haversine(lat, lon, m[0], m[1]) < 0.4:
                                m[0], m[1], m[3] = lat, lon, t
                                break
                        else:
                            self.cam_mem.append([lat, lon, 0.35, t])
                else:
                    remember(d['angle'], dist, CAM_OBS_SIZE.get(d.get('color'), 0.35))
        if DEPTH_OBS and t - self.t_db < 0.5:             # 깊이 부표 (색 무관)
            for b in self.dbuoys:
                remember(b.get('angle', 0.0), b.get('distance') or 0.0,
                         max(DEPTH_OBS_SIZE, (b.get('width') or 0.0) / 2))
        self.cam_mem = [m for m in self.cam_mem if t - m[3] < CAM_MEM_SEC]
        pts = []
        for lat, lon, size, _ in self.cam_mem:
            dist, brg = self._dist_brg((lat, lon))
            if dist < 0.2 or dist > CAM_OBS_MAX:
                continue
            a0 = -wrap(brg - self.psi)                # 라이다 기준(왼쪽+)
            w = math.atan2(size, dist) + math.radians(2)
            n = max(2, int(math.degrees(2 * w) / 1.5))
            for i in range(n + 1):
                pts.append((wrap(a0 - w + 2 * w * i / n), max(0.15, dist - size * 0.3)))
        return pts

    def _obstacle_circles(self):
        """배 기준 (앞 x, 왼쪽 y, 반경) 장애물 목록: 라이다 점 + 카메라 기억."""
        circ = []
        if self.scan is not None:
            for a, r in zip(*self.scan):
                if 0.05 < r < VFH_FAR + 1.0:
                    circ.append((r * math.cos(a), r * math.sin(a), 0.05))
        if self.task in CAM_OBS_TASKS and not AVOID_LIDAR_ONLY:
            self._cam_obstacles()                     # 기억 갱신
            for lat, lon, size, _ in self.cam_mem:
                dist, brg = self._dist_brg((lat, lon))
                if dist > VFH_FAR + 2.0:
                    continue
                a = -wrap(brg - self.psi)
                circ.append((dist * math.cos(a), dist * math.sin(a), size))
        return circ

    def _xte(self, lat, lon, s_pt, e_pt):
        b_line = bearing(*s_pt, *e_pt)
        ds = haversine(*s_pt, lat, lon)
        rel = wrap(bearing(*s_pt, lat, lon) - b_line)
        return ds * math.sin(rel), ds * math.cos(rel)

    def _vfh(self, goal_brg, s_pt=None, e_pt=None, half=None):
        """여러 방향 후보 경로 중 장애물과 VFH_SAFE 이상 떨어지고 통로를 안 벗어나는, 목표에 가장 가까운 방향 선택."""
        circ = self._obstacle_circles()
        th_goal = -wrap(goal_brg - self.psi)          # 라이다 기준(왼쪽+)
        xte_now = self._xte(self.lat, self.lon, s_pt, e_pt)[0] if half else 0.0
        best = None
        for look in (VFH_LOOK, 1.6):
            for deg in range(-90, 91, 5):
                th = math.radians(deg)
                c, sn = math.cos(th), math.sin(th)
                clear, blocked, far_blocked = 9.0, False, False
                for (x, y, rad) in circ:
                    s_ = x * c + y * sn
                    if s_ < 0.0 or s_ > VFH_FAR + rad:
                        continue
                    m = abs(-x * sn + y * c) - rad
                    if m < VFH_SAFE:
                        if s_ <= look + rad:
                            blocked = True
                            break
                        far_blocked = True
                    elif s_ <= look + rad:
                        clear = min(clear, m)
                if blocked:
                    continue
                if half:
                    end = project(self.lat, self.lon, wrap(self.psi - th), look)
                    xe = self._xte(*end, s_pt, e_pt)[0]
                    if abs(xe) > half - VFH_EDGE and abs(xe) > abs(xte_now) - 0.05:
                        continue
                    if abs(xte_now) > half - 1.0 and abs(xe) >= abs(xte_now) - 0.1:
                        continue                          # 줄 1 m 안쪽: 안쪽으로 향하는 경로만
                    far = project(self.lat, self.lon, wrap(self.psi - th), VFH_FAR)
                    if abs(self._xte(*far, s_pt, e_pt)[0]) > half - 0.3:
                        far_blocked = True
                cost = (abs(wrap(th - th_goal)) + 0.6 * max(0.0, 1.5 - clear) + 0.15 * abs(th)
                        + (VFH_FAR_W if far_blocked else 0.0)
                        + 0.4 * abs(wrap(th - getattr(self, '_vfh_prev', th))))   # 방향 오락가락 방지
                if best is None or cost < best[0]:
                    best = (cost, th, clear, look)
            if best:
                break
        if best is None:
            if getattr(self, 'novfh', None) is None:
                self.novfh = self.t_now
            el = self.t_now - self.novfh
            if half and el > VFH_FREE_SEC:                 # ① 통로 제한을 버리고 장애물만 피해 다시 찾기 (11/14)
                fwd_, turn_, info_ = self._vfh(goal_brg, s_pt, e_pt, None)
                return fwd_, turn_, '통로 밖으로 돌아서 감 | ' + info_
            if el < VFH_BACK_SEC:                          # ② 짧게 후진
                return -0.25, 0.0, f'모든 방향 막힘 - 후진 {el:.0f}/{VFH_BACK_SEC:.0f}초'
            sgn = 1.0 if self._openness(20, 110) >= self._openness(-110, -20) else -1.0
            if el < VFH_BACK_SEC + VFH_TURN_SEC:           # ③ 넓은 쪽으로 제자리 회전
                return 0.0, sgn * 0.5, f'모든 방향 막힘 - {"왼" if sgn > 0 else "오른"}쪽으로 회전'
            return NOGAP_SPEED, sgn * MAX_TURN, f'모든 방향 막힘 - {"왼" if sgn > 0 else "오른"}쪽으로 돌아서 감'   # ④
        self.novfh = None
        _, th, clear, look = best
        self._vfh_prev = th
        turn = max(-MAX_TURN, min(MAX_TURN, 1.6 * th))
        spd = getattr(self, 'spd', 0.0)
        if abs(th) > math.radians(VFH_PIVOT_DEG):       # 많이 꺾어야 함: 멈춘 뒤 제자리 회전
            if spd > 0.35:
                return -0.3, 0.0, f'경로 {math.degrees(th):+.0f}° - 먼저 브레이크 (속도 {spd:.1f})'
            return 0.0, turn, f'경로 {math.degrees(th):+.0f}° - 제자리 회전'
        return AVOID_SPEED, turn, f'경로 {math.degrees(th):+.0f}° 직진 (여유 {clear:.1f} m)'

    def _all_points(self, cam=None):
        """라이다 점 + (카메라를 쓰는 경우) 카메라 장애물 점.
        cam=False 면 라이다만, True 면 무조건 포함, None 이면 기존대로 CAM_OBS_TASKS 미션에서만."""
        if self.scan is None:
            base = ([], [])
        else:
            base = self.scan
        use = (self.task in CAM_OBS_TASKS) if cam is None else bool(cam)
        if use and self.lat is not None:
            cpts = self._cam_obstacles()
            if cpts:
                return list(base[0]) + [c[0] for c in cpts], list(base[1]) + [c[1] for c in cpts]
        return base

    def _front_points(self, max_r=12.0, half_deg=FRONT_HALF_DEG, cam=None):
        angles, ranges = self._all_points(cam)
        if not angles:
            return []
        out = []
        for a, r in zip(angles, ranges):
            if 0.05 < r < max_r and abs(a) <= math.radians(half_deg):
                out.append((a, r))
        return out

    def _clusters(self, max_r=12.0, half_deg=90.0):
        """라이다 점을 거리 연속성으로 묶어 물체 목록 [(각도, 최소거리)]."""
        pts = sorted(self._front_points(max_r, half_deg))
        cl, cur = [], []
        for a, r in pts:
            if cur and (abs(r - cur[-1][1]) > 0.35 or abs(a - cur[-1][0]) > math.radians(4)):
                cl.append(cur)
                cur = []
            cur.append((a, r))
        if cur:
            cl.append(cur)
        return [(sum(p[0] for p in c) / len(c), min(p[1] for p in c)) for c in cl if len(c) >= 2]

    def _openness(self, lo_deg, hi_deg, max_r=12.0):
        """그 각도 구간(라이다 기준, 왼쪽+)의 평균 빈 거리. 점이 없으면 99(완전히 비었음)."""
        angs, rngs = self._all_points(False)
        v = [(99.0 if r <= 0.05 else min(r, max_r)) for a, r in zip(angs or [], rngs or [])
             if math.radians(lo_deg) <= a <= math.radians(hi_deg)]
        return sum(v) / len(v) if v else 99.0

    def _guard(self, max_r=SIDE_GUARD):
        """옆·앞으로 max_r 이내 물체가 있으면 반대쪽으로 비키는 명령, 없으면 None."""
        near = [(a, r) for a, r in self._front_points(max_r=max_r, half_deg=110,
                                                      cam=False if AVOID_LIDAR_ONLY else None)]
        if not near:
            return None
        a, r = min(near, key=lambda x: x[1])
        away = -0.65 if a > 0 else 0.65
        if r < 0.8:                                    # 가까우면 후진하며 비킴 (관성으로 밀려 들어가는 것 방지)
            return (-0.25 if abs(a) < math.radians(70) else 0.0, away)
        return (0.10, away)

    def _avoid(self, goal_brg, danger):
        """전방에 danger 이내 물체가 있으면 회피 명령, 없으면 None."""
        cam = False if AVOID_LIDAR_ONLY else None      # 회피는 라이다만 (11/14)
        if danger <= 0:                                # 도킹·선회: 회피 완전히 끔 (비키기까지. 11/14 회의)
            return None
        if self.scan is None and (AVOID_LIDAR_ONLY or self.task not in CAM_OBS_TASKS):
            return None
        g = self._guard()
        if g:                                          # 옆으로 스칠 만큼 가까우면 반대쪽으로
            if getattr(self, 'nogap', None) is None:
                self.nogap = self.t_now
            if self.t_now - self.nogap <= NOGAP_TURN_SEC:
                return g
            # 가드가 NOGAP_TURN_SEC 넘게 계속 물리면 (= 맴돌이) 가드를 무시하고 아래 틈 찾기·돌아서 가기로 (11/14)
        pts = self._front_points(max_r=danger * 3, cam=cam)
        if not any(r < danger for _, r in pts):
            return None
        angles, ranges = self._all_points(cam)
        sel = [(a, r) for a, r in zip(angles, ranges) if abs(a) <= math.radians(110)]
        sel.sort()
        blocked = [(0.05 < r < danger) for _, r in sel]
        gaps, s = [], None
        for i, b in enumerate(blocked + [True]):
            if not b and s is None:
                s = i
            elif b and s is not None:
                if (sel[i - 1][0] - sel[s][0]) * danger >= MIN_GAP_M:
                    gaps.append(sel[(s + i - 1) // 2][0])
                s = None
        if not gaps:                                   # 틈 없음: 처음엔 제자리 회전, 길어지면 넓은 쪽으로 돌아서 감 (11/14 회의)
            if getattr(self, 'nogap', None) is None:
                self.nogap = self.t_now

            sgn = 1.0 if self._openness(20, 110) >= self._openness(-110, -20) else -1.0   # 넓은 쪽 (왼쪽 +)
            if self.t_now - self.nogap > NOGAP_TURN_SEC:
                return (NOGAP_SPEED, sgn * MAX_TURN)   # 통로 제한 무시하고 돌아서 감
            return (0.0, sgn * 0.5)                    # 먼저 넓은 쪽으로 제자리 회전
        self.nogap = None
        goal_rel = -wrap(goal_brg - self.psi)          # 라이다 기준(왼쪽+)으로 변환
        best = min(gaps, key=lambda g: abs(wrap(g - goal_rel)) + 0.3 * abs(g))
        turn = max(-MAX_TURN, min(MAX_TURN, 1.2 * best))
        return (AVOID_SPEED, turn)

    def _near_docks(self, dets):
        """도크 좌표를 알면 도크 근처 탐지만 남김 (탐색 미션 부표 등 같은 색 물체를 도크로 착각하지 않게)."""
        secs = [v for v in self.dock_sectors.values() if v is not None]
        if not secs or self.lat is None:
            return dets
        out = []
        for d in dets:
            dist = d.get('distance')
            brg = wrap(self.psi - d['angle'])                       # 표식의 절대 방위
            if dist:
                pos = project(self.lat, self.lon, brg, dist)
                if min(haversine(*pos, *v) for v in secs) < DOCK_NEAR_R:
                    out.append(d)
                    continue
            # 멀어서 거리가 없거나 부정확할 때: 방향이 도크 칸 방향과 12° 안이면 도크 표식으로 인정
            if min(abs(wrap(brg - bearing(self.lat, self.lon, *v))) for v in secs) < math.radians(12):
                out.append(d)
        return out

    def _not_visited(self, dets):
        """이미 지나온 구조물(위치유지 구역, 도크) 근처에 있는 탐지는 뺌."""
        if not self.visited_structures or self.lat is None:
            return dets
        out = []
        for d in dets:
            dist = d.get('distance')
            if not dist:
                out.append(d)
                continue
            pos = project(self.lat, self.lon, wrap(self.psi - d['angle']), dist)
            if all(haversine(*pos, *v) > STRUCT_EXCLUDE_R for v in self.visited_structures):
                out.append(d)
        return out

    def _brake(self):
        """속도가 남아 있으면 후진 브레이크 명령, 아니면 None. BRAKE_MAX_SEC 넘으면 포기 (무한 후진 방지, 11/14)."""
        if getattr(self, 'spd', 0.0) <= BRAKE_SPD:
            self._t_brake0 = None
            return None
        if getattr(self, '_t_brake0', None) is None:
            self._t_brake0 = self.t_now
        if self.t_now - self._t_brake0 > BRAKE_MAX_SEC:
            return None
        return -0.3, 0.0, f'도착 후 브레이크 (속도 {self.spd:.1f} m/s, {self.t_now - self._t_brake0:.1f}/{BRAKE_MAX_SEC:.1f}초)'

    def _watchdog(self, t, d):
        """목표까지 거리 d가 STUCK_SEC 동안 줄지 않으면 탈출 명령(후진 2초 -> 회전 2초), 아니면 None."""
        w = self.wd
        if t < w['esc']:
            left = w['esc'] - t
            no_back = self.task == 'orbit' or (self.task == 'avoid' and M5_MODE == 'simple')   # 미션4, 미션5: 후진 없이 회전만
            if left > 4.0 - STUCK_BACK_SEC and not no_back:
                return (-0.3, 0.0, '멈춤 감지 - 후진')
            return (0.0, 0.6, '멈춤 감지 - 방향 전환')
        if d < w['best'] - 0.7:
            w['best'], w['t'] = d, t
        elif t - w['t'] > STUCK_SEC:
            w['esc'], w['t'], w['best'] = t + 4.0, t + 4.0, d
            self.log(f'[{TASK_NAME_KR.get(self.task, self.task)}] {STUCK_SEC:.0f}초간 진행 없음 -> 후진 후 방향 전환')
        return None

    def _fresh_dets(self, t, color=None, shape=None):
        if t - self.t_dets > 1.0:
            return []
        out = []
        for d in self.dets:
            if color and d.get('color') != color:
                continue
            if shape and d.get('shape') != shape:
                continue
            out.append(d)
        return out

    # ---------- 메인 ----------
    def step(self, t):
        if self.finished:
            return 0.0, 0.0, '전체 완료'

        # ---- 출발 전진: 미션 판단 전에 일단 앞으로 PRE_FORWARD_M 만큼 (도크 벗어나기 + INS 정렬) ----
        if not self.pf['done']:
            f = self.pf
            if f['t0'] is None:
                f['t0'] = t
                self.log(f'[출발] 미션 시작 전 {PRE_FORWARD_M:.1f} m 직진 (도크 벗어나기 + INS 정렬)')
            if f['p0'] is None and self.lat is not None:
                f['p0'] = (self.lat, self.lon)
            used = t - f['t0']
            gone = haversine(*f['p0'], self.lat, self.lon) if (f['p0'] and self.lat is not None) else None
            front = [r for a, r in self._front_points(max_r=PRE_FORWARD_CLEAR, half_deg=30)]
            if front:
                self.log(f'[출발] 앞 {min(front):.1f} m 막힘 -> 전진 중단, 미션 시작')
            elif gone is not None and gone >= PRE_FORWARD_M - 0.1:
                self.log(f'[출발] {gone:.1f} m 전진 완료 -> 미션 시작')
            elif used > PRE_FORWARD_SEC:
                self.log(f'[출발] 전진 {used:.0f}초 -> 미션 시작' +
                         (f' (이동 {gone:.1f} m)' if gone is not None else ' (GPS 없어 거리 확인 못 함)'))
            else:
                prog = f'{gone:.1f} m' if gone is not None else f'{used:.0f}초'
                return PRE_FORWARD_SPEED, 0.0, f'출발 전진 {prog} / {PRE_FORWARD_M:.1f} m'
            f['done'] = True
            self.t_phase = self.wd['t'] = t
            self.wd['best'], self.wd['esc'] = 1e9, 0.0
            return 0.0, 0.0, '출발 전진 끝'

        if self.lat is None or t - self.t_gps > GPS_TIMEOUT:
            raw_ok = t - getattr(self, 't_raw', -1e9) < 1.0             # GPS 데이터는 오고 있음 (정렬만 안 됨)
            if raw_ok and self.lat is None:                              # 아직 한 번도 위치를 못 받은 출발 직후만
                if not hasattr(self, 't_align0'):
                    self.t_align0 = t
                    self.log(f'[정렬] GPS 데이터는 오는데 위치 없음 -> 앞이 비었으면 {ALIGN_DRIVE_SEC:.0f}초까지 저속 직진')
                used = t - self.t_align0
                front = [r for a, r in self._front_points(max_r=ALIGN_FRONT_CLEAR, half_deg=25)]
                if used < ALIGN_DRIVE_SEC and not front:
                    return ALIGN_DRIVE_SPEED, 0.0, f'정렬 위해 직진 {used:.0f}/{ALIGN_DRIVE_SEC:.0f}초'
                if front:
                    return 0.0, 0.0, f'정렬 대기 - 앞 {min(front):.1f} m 막힘, 정지'
                return 0.0, 0.0, '정렬 직진 시간 끝 - GPS 대기 정지'
            return 0.0, 0.0, 'GPS 대기 - 정지'
        task = self.task
        s_pt, e_pt = self.T[TASK_KEYS[task][0]], self.T[TASK_KEYS[task][1]]

        if not getattr(self, '_clock_ok', False):             # 첫 GPS 수신 시각으로 타이머 다시 맞춤 (처음엔 t=0 으로 만들어져서 바로 시간 초과되던 버그)
            self._clock_ok = True
            self.t_phase = t
            self.wd = {'best': 1e9, 't': t, 'esc': 0.0}
        self.t_now = t
        if self.phase == 'GO_START':
            go_pt = s_pt
            if task == 'avoid' and not NO_ENTRY:                  # 입구 바깥에서 멈추고 입구를 찾음
                go_pt = project(*s_pt, wrap(bearing(*s_pt, *e_pt) + math.pi), ENTRY_PRE)
            done, cmd, d = self._goto(go_pt)
            if not done and t - self.t_phase > GO_START_MAX:
                self.log(f'[{TASK_NAME_KR[task]}] 시작점까지 {GO_START_MAX:.0f}초 넘게 못 감(남은 {d:.0f} m) -> 여기서 미션 시작')
                done = True
            if done:
                self._set_phase(t, 'TASK')
                return 0.0, 0.0, '시작점 도착'
            m5_nob = task == 'avoid' and M5_MODE == 'simple'     # 미션5 단순형: m5s 가는 길에도 후진 금지
            esc = None if m5_nob else self._watchdog(t, d)
            if esc:
                return esc
            av = self._avoid(bearing(self.lat, self.lon, *s_pt), DANGER.get(task, 1.5))
            if av and m5_nob:
                av = (max(0.0, av[0]), av[1])
            return (*(av or cmd), f'시작점까지 {d:.1f} m' + (' (회피)' if av else ''))

        p = self.pt
        lim = TASK_TIMEOUT.get(task)
        busy = task == 'dock' and p.get('sub') in ('DOCKED', 'BACK')
        if lim and not p.get('timed_out') and not busy and t - self.t_phase > lim:
            p['timed_out'] = True
            self.log(f'[{TASK_NAME_KR[task]}] {lim}초 초과 -> 이 미션 포기하고 종료점으로')
        if p.get('timed_out'):
            return self._go_end(t, e_pt, NAV_SPEED, ' (시간초과)')
        fn = getattr(self, f'_task_{task}')
        return fn(t, s_pt, e_pt)

    # ---------- 미션별 ----------
    def _task_transit(self, t, s_pt, e_pt):
        return self._go_end(t, e_pt, NAV_SPEED)

    def _go_end(self, t, e_pt, speed, extra=''):
        if self.task in SLOW_EXIT_TASKS and (t - self.t_phase) < 1e9:    # 부표 사이에서 빠져나올 땐 처음 EXIT_SLOW_M 를 천천히
            st = self.pt.setdefault('exit_from', (self.lat, self.lon))
            if haversine(*st, self.lat, self.lon) < EXIT_SLOW_M:
                speed = min(speed, EXIT_SLOW_SPEED)
        done, cmd, d = self._goto(e_pt, speed)
        if done:
            self._next_task(t)
            return 0.0, 0.0, '종료점 도착'
        esc = self._watchdog(t, d)
        if esc:
            return esc
        av = self._avoid(bearing(self.lat, self.lon, *e_pt), DANGER.get(self.task, 1.5))
        if av and self.task == 'avoid' and M5_MODE == 'simple':
            av = (max(0.0, av[0]), av[1])                     # 미션5는 후진 금지
        return (*(av or cmd), f'종료점까지 {d:.1f} m{extra}' + (' (회피)' if av else ''))

    def _entry_gap(self, b_line, xte):
        """진행 방향 앞 ENTRY_LOOK m 안 장애물(라이다+카메라)을 통로 좌표로 놓고, 통로 안에서 벌어진 틈 중 중심선에 가장 가까운 것.
        반환 (틈 가운데 옆 위치[m, 왼쪽+, 배 기준], 앞 거리, 폭) 또는 None"""
        rot = wrap(self.psi - b_line)                       # 배 기준 각 -> 통로 기준 각
        pts = []
        angs, rngs = self._all_points(True if ENTRY_USE_CAM else False)   # 입구 찾기만은 카메라도 사용
        for a, r in zip(angs or [], rngs or []):
            if 0.05 < r < ENTRY_LOOK + 2.0:
                a2 = a - rot                                  # 통로 방향 기준 (왼쪽+)
                x, y = r * math.cos(a2), r * math.sin(a2)
                if 0.3 < x < ENTRY_LOOK:
                    pts.append((y, x))
        if len(pts) < 2:
            return None
        x_first = min(p[1] for p in pts)                     # 가장 앞줄(입구 줄)만: 제일 가까운 점에서 1.5 m 안
        pts = [p for p in pts if p[1] <= x_first + 1.5]
        c_left = xte + AVOID_CORRIDOR_HALF                    # 통로 왼쪽 끝 (배 기준 왼쪽+). xte>0 = 배가 선 오른쪽
        c_right = xte - AVOID_CORRIDOR_HALF
        ys = sorted([p for p in pts if c_right - 0.5 < p[0] < c_left + 0.5])
        if len(ys) < 2:
            return None
        cl = [[ys[0]]]                                       # 옆으로 0.5 m 넘게 떨어지면 다른 물체로 묶음
        for q in ys[1:]:
            if q[0] - cl[-1][-1][0] > 0.5:
                cl.append([q])
            else:
                cl[-1].append(q)
        cen = [(sum(q[0] for q in c) / len(c), min(q[1] for q in c)) for c in cl]   # 물체 가운데(옆), 앞 거리
        best = None
        for (y0, x0), (y1, x1) in zip(cen[:-1], cen[1:]):
            gap = y1 - y0                                       # 물체 가운데끼리 간격 (= 부표 사이 거리)
            if ENTRY_MIN_GAP <= gap <= ENTRY_MAX_GAP:
                yc = (y0 + y1) / 2
                score = abs(gap - ENTRY_GAP_EXPECT) + 0.3 * abs(yc - xte)   # 입구 폭에 가까운 틈 우선, 그다음 중심선
                if best is None or score < best[0]:
                    best = (score, yc, min(x0, x1), gap)
        return None if best is None else best[1:]

    def _task_avoid_old(self, t, s_pt, e_pt):
        """통로(시작점-끝점 선 ± AVOID_CORRIDOR_HALF) 안에서 라이다+카메라 장애물을 보며 경로 후보 중 안전한 방향 선택."""
        p = self.pt
        b_line = bearing(*s_pt, *e_pt)
        if NO_ENTRY and not p.get('entered'):                  # 입구 표시가 없는 코스: 찾지 않고 바로 회피
            p['entered'] = True
            self.log('[장애물] 입구 찾기 없음 -> 시작점에서 끝점까지 가며 회피')
        if not p.get('entered'):                               # ---- 입구(흰 부표 사이 틈) 찾아서 들어가기 ----
            xte0, along0 = self._xte(self.lat, self.lon, s_pt, e_pt)
            if 'e_start' not in p:
                p['e_start'] = (self.lat, self.lon)
                p['e_t0'] = t
                self.log(f'[장애물] 입구 찾기 시작 (진행 방향 {math.degrees(b_line) % 360:.0f}°)')
            g = self._entry_gap(b_line, xte0)
            if g is not None and 'gap_pt' in p:                 # 이미 고른 입구와 1 m 넘게 다른 틈은 무시 (흔들림 방지)
                cand = project(*project(self.lat, self.lon, b_line, g[1]), wrap(b_line - math.pi / 2), g[0])
                if haversine(*cand, *p['gap_pt']) > 1.0:
                    g = None
            if 'gap_pt' not in p and t - p['e_t0'] < ENTRY_WAIT_SEC:     # 처음엔 멈춰서 보기
                br = self._brake()
                if br:
                    return br
                if g is None:
                    e = wrap(b_line - self.psi)
                    return 0.0, max(-0.4, min(0.4, -1.2 * e)), f'입구 바깥에서 입구 보는 중 ({t - p["e_t0"]:.0f}/{ENTRY_WAIT_SEC:.0f}초)'
            if g is not None:
                yc, xg, w = g
                if 'gap_pt' not in p or p.get('gap_t', -1e9) < t - 2.0:
                    p['gap_pt'] = project(*project(self.lat, self.lon, b_line, xg), wrap(b_line - math.pi / 2), yc)
                    if not p.get('gap_log'):
                        p['gap_log'] = True
                        self.log(f'[장애물] 입구 발견: 폭 {w:.1f} m, {xg:.1f} m 앞, 옆 {yc:+.1f} m')
                p['gap_t'] = t
            if 'gap_pt' in p:                                   # 입구 가운데를 통로 방향으로 통과
                fwd_pt = project(*p['gap_pt'], b_line, 5.0)
                gx, gal = self._xte(self.lat, self.lon, p['gap_pt'], fwd_pt)   # gx: 입구선에서 옆(+오른쪽), gal: 입구까지(-앞)
                if gal > 0.8:
                    p['entered'] = True
                    fwd_ = project(*p['gap_pt'], b_line, 5.0)
                    ex_, eal = self._xte(*e_pt, p['gap_pt'], fwd_)          # 출구(m5e)를 입구 중심선 위로 옮김
                    e_adj = project(*p['gap_pt'], b_line, max(eal, 3.0))
                    p['adj'] = (p['gap_pt'], e_adj)
                    self.log(f'[장애물] 입구 통과 -> 통로 중심선을 입구 가운데로 맞춤 (출구 옆으로 {ex_:+.1f} m 보정) -> 장애물 회피 시작')
                elif not p.get('lined'):
                    if gal > -1.2 and abs(gx) > 0.5:             # 너무 가까운데 옆으로 어긋남: 뒤로 빼기
                        e = wrap(b_line - self.psi)
                        return -0.3, max(-0.4, min(0.4, -1.2 * e)), f'입구에 너무 가까움 - 후진 (옆 {gx:+.1f} m)'
                    pre = project(*p['gap_pt'], wrap(b_line + math.pi), 1.8)   # 입구 1.8 m 앞 정렬 지점
                    done, cmd, dpre = self._goto(pre, ENTRY_SPEED, radius=0.5)
                    if not done:
                        return (*cmd, f'입구 앞 정렬 지점으로 ({dpre:.1f} m, 입구 옆 {gx:+.1f} m)')
                    e = wrap(b_line - self.psi)
                    if abs(e) > math.radians(10):
                        br = self._brake()
                        if br:
                            return br
                        return 0.0, max(-0.45, min(0.45, -1.2 * e)), f'입구 정면으로 정렬 ({math.degrees(e):+.0f}°)'
                    p['lined'] = True
                    self.log('[장애물] 입구 정면 정렬 -> 직진 통과')
                    return 0.0, 0.0, '입구 정렬 완료'
                else:
                    aim = wrap(b_line - max(-math.radians(25), min(math.radians(25), math.atan2(gx, 1.5))))
                    fwd, turn = self._steer_to(aim, ENTRY_SPEED)
                    return fwd, turn, f'입구 통과 중 (입구까지 {-gal:.1f} m, 옆 {gx:+.1f} m)'
            else:
                gone = haversine(*p['e_start'], self.lat, self.lon)
                if gone < ENTRY_SEARCH_MAX:                    # 안 보이면 중심선 따라 천천히 가며 찾기
                    aim = wrap(b_line - math.atan(AVOID_XTE_K * xte0))
                    av = self._avoid(aim, 0.8)
                    fwd, turn = self._steer_to(aim, ENTRY_SPEED)
                    return (*(av or (fwd, turn)), f'입구 찾는 중 ({gone:.1f}/{ENTRY_SEARCH_MAX:.0f} m)' + (' (회피)' if av else ''))
                p['entered'] = True
                self.log(f'[장애물] {ENTRY_SEARCH_MAX:.0f} m 가도 입구 못 봄 -> 그대로 장애물 회피 시작')
        if p.get('adj'):                                       # 입구 기준으로 맞춘 중심선·출구 사용
            s_pt, e_pt = p['adj']
        d_end, b_end = self._dist_brg(e_pt)
        if d_end <= ARRIVE_R:
            return self._go_end(t, e_pt, NAV_SPEED * 0.6)
        L = haversine(*s_pt, *e_pt)
        xte, along = self._xte(self.lat, self.lon, s_pt, e_pt)   # xte>0: 진행방향 기준 오른쪽
        b_line = bearing(*s_pt, *e_pt)
        goal = b_end if along > L - 2.0 else wrap(b_line - math.atan(AVOID_XTE_K * xte))
        esc = self._watchdog(t, d_end)
        if esc:
            return esc
        front = [r for a, r in self._front_points(max_r=0.8, half_deg=60)]
        if front and getattr(self, 'spd', 0.0) > 0.2:   # 앞이 바로 막힘: 회전보다 브레이크 먼저
            return -0.35, 0.0, f'앞 {min(front):.1f} m - 브레이크'
        inside = -1.0 < along < L + 1.0
        fwd, turn, info = self._vfh(goal, s_pt, e_pt, AVOID_CORRIDOR_HALF if inside else None)
        return fwd, turn, f'{info} | 끝까지 {d_end:.1f} m, 옆 {xte:+.1f} m'

    def _gate_guard(self, t, b, s_pt, e_pt):
        """미션1: 빨강 줄·초록 줄 사이에서 안 나가게 목표 방위 b 를 보정. 반환 (보정된 방위, 이유)"""
        why = []
        xte, _ = self._xte(self.lat, self.lon, s_pt, e_pt)          # +면 선의 오른쪽
        if abs(xte) > GATE_CORR_HALF:                                 # ① 좌표 통로
            b_line = bearing(*s_pt, *e_pt)
            b = wrap(b_line - max(-math.radians(45), min(math.radians(45), math.atan2(xte, 1.0))))
            why.append(f'통로선 복귀 {xte:+.1f} m')
        c = 0.0                                                       # 왼쪽 + 보정각
        L = Rr = 99.0                                                 # ② 라이다: 좌우 가까운 물체와의 옆 간격
        angs, rngs = self._all_points()
        for a, r in zip(angs or [], rngs or []):
            if 0.05 < r < 3.0:
                x, y = r * math.cos(a), r * math.sin(a)
                if -0.3 <= x <= 2.5:
                    if y > 0:
                        L = min(L, y)
                    else:
                        Rr = min(Rr, -y)
        if L < GATE_SIDE_CLEAR and Rr < GATE_SIDE_CLEAR:
            c += math.atan2((L - Rr) / 2.0, 1.5); why.append('라이다 좌우 가운데')
        elif L < GATE_SIDE_CLEAR:
            c -= math.atan2(GATE_SIDE_CLEAR - L, 1.5); why.append(f'라이다 왼쪽 {L:.1f} m')
        elif Rr < GATE_SIDE_CLEAR:
            c += math.atan2(GATE_SIDE_CLEAR - Rr, 1.5); why.append(f'라이다 오른쪽 {Rr:.1f} m')
        for d in self._fresh_dets(t):                                 # ③ 색: 빨강은 오른쪽, 초록은 왼쪽에
            dist = d.get('distance')
            if not dist or dist > 4.0 or d.get('color') not in (GATE_LEFT, GATE_RIGHT):
                continue
            if 0 < GATE_PASS_SKIP and dist < GATE_PASS_SKIP:          # 이미 스치며 통과하는 중이면 밀어내지 않음
                why.append(f'{"빨강" if d["color"] == GATE_RIGHT else "초록"} 통과중({dist:.1f} m) - 가드 생략')
                continue
            x, y = dist * math.cos(d['angle']), dist * math.sin(d['angle'])
            if x <= 0.0:
                continue
            if d['color'] == GATE_RIGHT and y > -GATE_BUOY_CLEAR:
                c += math.atan2(y + GATE_BUOY_CLEAR, 1.5); why.append('빨강 너무 가까움->왼쪽')
            elif d['color'] == GATE_LEFT and y < GATE_BUOY_CLEAR:
                c -= math.atan2(GATE_BUOY_CLEAR - y, 1.5); why.append('초록 너무 가까움->오른쪽')
        c = max(-math.radians(45), min(math.radians(45), c))
        return wrap(b - c), why

    # ================= 미션5 단순 전진형 (11/15 동료2안 반영: A* 길잡이) =================
    def _task_avoid(self, t, s_pt, e_pt):
        if M5_MODE == 'old':
            return self._task_avoid_old(t, s_pt, e_pt)
        return self._task_avoid_simple(t, s_pt, e_pt)

    def _m5_frame(self, s_pt, e_pt):
        """배의 통로 좌표 (along, xte[오른쪽+]) 와 통로 기준 뱃머리 각 rel(오른쪽으로 틀면 +)."""
        xte, along = self._xte(self.lat, self.lon, s_pt, e_pt)
        return along, xte, wrap(self.psi - bearing(*s_pt, *e_pt))

    def _m5_update_mem(self, s_pt, e_pt):
        """지금 라이다 점을 통로 좌표로 바꿔 기억. 0.16 m 칸마다 최신 1개, M5_MEM_SEC 지나면 지움."""
        p = self.pt
        mem = p.setdefault('mem', {})
        if self.scan is None or self.t_now - self.t_scan > 0.5:
            return
        if p.get('mem_t') == self.t_scan:
            return
        p['mem_t'] = self.t_scan
        A0, X0, rel = self._m5_frame(s_pt, e_pt)
        c, sn = math.cos(rel), math.sin(rel)
        now = self.t_now
        for a, r in zip(*self.scan):
            if 0.05 < r < 8.0:
                x, y = r * math.cos(a), r * math.sin(a)
                A = A0 + x * c + y * sn
                X = X0 + x * sn - y * c
                mem[(round(A / 0.16), round(X / 0.16))] = (A, X, now)
        if M5_MEM_SEC > 0:
            for k in [k for k, v in mem.items() if now - v[2] > M5_MEM_SEC]:
                del mem[k]

    def _m5_obs_corr(self, s_pt, e_pt):
        """통로 좌표 장애물 목록. 기억 켜져 있으면 기억, 아니면 지금 스캔만."""
        if M5_MEM_SEC > 0:
            self._m5_update_mem(s_pt, e_pt)
            return [(A, X) for A, X, _ in self.pt.get('mem', {}).values()]
        out = []
        if self.scan is not None and self.t_now - self.t_scan < 0.5:
            A0, X0, rel = self._m5_frame(s_pt, e_pt)
            c, sn = math.cos(rel), math.sin(rel)
            for a, r in zip(*self.scan):
                if 0.05 < r < 8.0:
                    x, y = r * math.cos(a), r * math.sin(a)
                    out.append((A0 + x * c + y * sn, X0 + x * sn - y * c))
        return out

    def _m5_obs_boat(self, s_pt, e_pt, max_r):
        """장애물을 배 기준 (x 앞, y 왼쪽) 으로."""
        if M5_MEM_SEC <= 0:
            out = []
            if self.scan is not None and self.t_now - self.t_scan < 0.5:
                for a, r in zip(*self.scan):
                    if 0.05 < r < max_r:
                        out.append((r * math.cos(a), r * math.sin(a)))
            return out
        A0, X0, rel = self._m5_frame(s_pt, e_pt)
        c, sn = math.cos(rel), math.sin(rel)
        out = []
        for A, X in self._m5_obs_corr(s_pt, e_pt):
            dA, dX = A - A0, X - X0
            if dA * dA + dX * dX < max_r * max_r:
                out.append((dA * c + dX * sn, dA * sn - dX * c))
        return out

    def _m5_vobs_corr(self, v, s_pt, e_pt):
        x, a = self._xte(*v, s_pt, e_pt)
        return a, x

    def _m5_astar(self, s_pt, e_pt, L):
        """통로 격자 A*: 지금 위치 -> 끝점 근처. 경로(통로 좌표 점 목록) 또는 None."""
        import heapq
        st = M5_ASTAR_CELL
        A0, X0, _ = self._m5_frame(s_pt, e_pt)
        lim = M5_HALF - 0.5
        jmax = int(lim / st)
        i0 = int(math.floor(max(-1.0, min(A0, L)) / st))
        iend = int(math.ceil((L + 0.5) / st))
        lo = max(int(math.floor(-1.0 / st)), i0 - 4)
        start = (i0, max(-jmax, min(jmax, int(round(X0 / st)))))
        blocked, soft = set(), {}
        cells = {(round(A / st), round(X / st)) for A, X in self._m5_obs_corr(s_pt, e_pt)}
        cells |= {(round(self._m5_vobs_corr(v, s_pt, e_pt)[0] / st), round(self._m5_vobs_corr(v, s_pt, e_pt)[1] / st))
                  for v in self.pt.get('vobs', [])}
        R = int(math.ceil(M5_ASTAR_SOFT / st))
        for ci, cj in cells:
            if ci < lo - R or ci > iend + R:
                continue
            for di in range(-R, R + 1):
                for dj in range(-R, R + 1):
                    d = math.hypot(di, dj) * st
                    if d < M5_ASTAR_BLOCK:
                        blocked.add((ci + di, cj + dj))
                    elif d < M5_ASTAR_SOFT:
                        k = (ci + di, cj + dj)
                        pen = 3.0 * (M5_ASTAR_SOFT - d) ** 2
                        if pen > soft.get(k, 0.0):
                            soft[k] = pen
        blocked.discard(start)
        goal_i = int(round((L - 0.5) / st))
        q = [(max(0, goal_i - start[0]), 0.0, start)]
        cost, prev = {start: 0.0}, {}
        n = 0
        while q and n < 20000:
            n += 1
            _, c0, pnt = heapq.heappop(q)
            if c0 != cost[pnt]:
                continue
            if pnt[0] >= goal_i:
                path = [pnt]
                while pnt != start:
                    pnt = prev[pnt]
                    path.append(pnt)
                return [(i * st, j * st) for i, j in reversed(path)]
            i, j = pnt
            for di, dj in ((1, 0), (1, 1), (1, -1), (0, 1), (0, -1), (-1, 0), (-1, 1), (-1, -1)):
                nx = (i + di, j + dj)
                if nx[0] < lo or nx[0] > iend or abs(nx[1]) > jmax or nx in blocked:
                    continue
                if di and dj and ((i + di, j) in blocked or (i, j + dj) in blocked):
                    continue
                c1 = c0 + math.hypot(di, dj) * (1.0 + 0.02 * abs(nx[1]) + soft.get(nx, 0.0))
                if c1 < cost.get(nx, 1e18):
                    cost[nx] = c1
                    prev[nx] = pnt
                    heapq.heappush(q, (c1 + max(0, goal_i - nx[0]), c1, nx))
        return None

    def _m5_guide(self, s_pt, e_pt, L):
        """A* 경로에서 M5_ASTAR_LOOK 앞 점 방향(절대 방위). 경로 없으면 None."""
        p = self.pt
        if self.t_now - p.get('plan_t', -1e9) >= 0.5:
            p['plan_t'] = self.t_now
            p['route'] = self._m5_astar(s_pt, e_pt, L)
            if p['route'] is None and not p.get('route_fail_log'):
                p['route_fail_log'] = True
                self.log('[장애물] A* 경로 없음 -> 직선 목표로 (밀고 가기)')
        route = p.get('route')
        if not route:
            return None
        A0, X0, _ = self._m5_frame(s_pt, e_pt)
        tgt = route[-1]
        for A, X in route:
            if A >= A0 - 0.3 and math.hypot(A - A0, X - X0) >= M5_ASTAR_LOOK:
                tgt = (A, X)
                break
        return wrap(bearing(*s_pt, *e_pt) + math.atan2(tgt[1] - X0, tgt[0] - A0))

    def _m5_paths(self, s_pt, e_pt, th_goal, xte):
        """경로 후보마다 (배 기준 각[왼쪽+], 처음 막히는 거리, 옆 여유). 후보 방향은 '통로 방향 +-75도'로 고정 ->
        배가 아무리 돌아가 있어도 뒤쪽(진행 반대)을 목표로 삼지 않음. 통로 밖으로 나가는 후보는 뺌."""
        pts = [(x, y, 0.0) for x, y in self._m5_obs_boat(s_pt, e_pt, M5_LOOK + 1.0)]
        for vlat, vlon in self.pt.get('vobs', []):         # 끼였던 곳(가상 장애물)도 장애물로
            dist, brg = self._dist_brg((vlat, vlon))
            if dist < M5_LOOK + 2.0:
                a = -wrap(brg - self.psi)
                pts.append((dist * math.cos(a), dist * math.sin(a), M5_VOBS_R))
        b_line = bearing(*s_pt, *e_pt)
        out = []
        for deg in range(-75, 76, 5):
            h = wrap(b_line + math.radians(deg))           # 절대 방위 후보
            end = project(self.lat, self.lon, h, 2.0)
            xe = self._xte(*end, s_pt, e_pt)[0]
            if abs(xe) > M5_HALF - M5_EDGE_IN and abs(xe) > abs(xte) - 0.05:
                continue                                   # 2 m 앞에서 여유선을 넘고 바깥으로 가는 후보 제외
            th = -wrap(h - self.psi)                       # 배 기준(왼쪽+)
            c, sn = math.cos(th), math.sin(th)
            hit, clear = M5_LOOK, 9.0
            for x, y, rad in pts:
                s_ = x * c + y * sn
                if s_ <= 0.0 or s_ > M5_LOOK + rad:
                    continue
                m = abs(-x * sn + y * c) - rad             # 경로 중심선과의 옆 간격
                if m < M5_SAFE:
                    hit = min(hit, max(0.0, s_ - rad))
                else:
                    clear = min(clear, m)
            out.append((th, hit, clear))
        return out

    def _m5_open_side(self, s_pt, e_pt, xte):
        """끼었을 때 피할 쪽: 통로 안에서 더 열린 쪽 (+1 왼쪽 / -1 오른쪽). 경계에 붙은 쪽은 불리하게."""
        room_l = M5_HALF + xte          # xte>0 = 선 오른쪽 -> 왼쪽 여유가 큼
        room_r = M5_HALF - xte

        def blocked_ratio(lo, hi):
            if self.scan is None:
                return 0.5
            n = k = 0
            for a, r in zip(*self.scan):
                if math.radians(lo) <= a <= math.radians(hi):
                    n += 1
                    if 0.05 < r < 3.0:
                        k += 1
            return k / n if n else 0.5
        bl = blocked_ratio(15, 100) if room_l > 1.0 else 9.0     # 경계까지 1 m도 없으면 그쪽은 안 감
        br = blocked_ratio(-100, -15) if room_r > 1.0 else 9.0
        return 1.0 if bl <= br else -1.0

    def _task_avoid_simple(self, t, s_pt, e_pt):
        """m5s -> m5e 직진. 경계(반폭 M5_HALF) > 전진 > 회피. 정지 없음, 끼였을 때만 후진."""
        p = self.pt
        if not p.get('m5_init'):
            p.update(m5_init=True, sub='RUN', ref=(t, self.lat, self.lon), stucks=[], esc=None)
            self.log(f'[장애물] 단순 전진형 시작 (반폭 {M5_HALF:.1f} m, 출력 {M5_SPEED:.2f}, '
                     f'A* {"켬" if M5_ASTAR else "끔"}, 기억 {M5_MEM_SEC:.1f}초, 후진은 끼임 때만)')
        d_end, b_end = self._dist_brg(e_pt)
        if d_end <= ARRIVE_R:
            return self._go_end(t, e_pt, NAV_SPEED * 0.6)
        L = haversine(*s_pt, *e_pt)
        b_line = bearing(*s_pt, *e_pt)
        xte, along = self._xte(self.lat, self.lon, s_pt, e_pt)     # xte>0: 진행방향 기준 오른쪽
        tail = f' | 끝까지 {d_end:.1f} m, 옆 {xte:+.1f} m'

        # ---- 끼임 탈출 중: 후진 -> 한쪽으로 틀어 전진 ----
        esc = p.get('esc')
        if esc:
            if t < esc['back_until']:
                p['sub'] = 'BACK'
                return M5_BACK_SPD, 0.0, f'끼임 - 후진 ({esc["back_until"] - t:.1f}초 남음)' + tail
            if t < esc['dodge_until']:
                err = xte - esc['target']                       # +면 목표가 왼쪽
                if abs(err) > 0.3:
                    p['sub'] = 'DODGE'
                    blocked = any(r < 1.0 for _, r in self._front_points(max_r=1.0, half_deg=25, cam=False))
                    lim_ = math.radians(80 if blocked else 55)  # 바로 앞이 막혔으면 거의 옆으로 틀어 미끄러지듯 비킴
                    aim = wrap(b_line - max(-lim_, min(lim_, math.atan2(err, 0.6 if blocked else 1.0))))
                    fwd, turn = self._steer_to(aim, M5_SLOW)
                    return (max(fwd, M5_SLOW * 0.8), turn,
                            f'끼임 - {"왼" if esc["side"] > 0 else "오른"}쪽으로 비키며 전진 (남은 옆 {abs(err):.1f} m)' + tail)
            p['esc'] = None
            p['ref'] = (t, self.lat, self.lon)
            p['pass_until'] = along + 2.5                    # 비킨 뒤 2.5 m는 중심선으로 당기지 않음

        # ---- 끼임 판정 ----
        rt, rlat, rlon = p['ref']
        if haversine(rlat, rlon, self.lat, self.lon) > M5_STUCK_M:
            p['ref'] = (t, self.lat, self.lon)
        elif t - rt > M5_STUCK_SEC:
            here = (self.lat, self.lon)
            side = self._m5_open_side(s_pt, e_pt, xte)
            same = [z for z in p['stucks'] if haversine(*z['pos'], *here) < M5_SAME_R]
            if same:
                side = -same[-1]['side']                     # 같은 자리에서 또 끼임: 지난번 반대쪽
                why = f'같은 자리 {len(same) + 1}번째 -> 지난번 반대쪽'
            else:
                why = '더 열린 쪽'
            p['stucks'].append({'pos': here, 'side': side})
            vo = project(self.lat, self.lon, self.psi, M5_VOBS_AHEAD)   # 막힌 물체 위치(뱃머리 앞)를 기억
            if all(haversine(*vo, *v) > 0.6 for v in p.setdefault('vobs', [])):
                p['vobs'].append(vo)
            lim = M5_HALF - M5_EDGE_IN
            if same:                                         # 같은 자리 재끼임: 통로 끝까지 크게 비킴
                target = -side * lim
            else:
                target = max(-lim, min(lim, xte - side * M5_DODGE_M))   # side +1 = 왼쪽 = xte 감소
            no_back = len(same) >= M5_BACK_MAX               # 같은 자리 반복이 많으면 후진 생략
            back = 0.0 if no_back else M5_BACK_SEC_P
            p['esc'] = {'back_until': t + back, 'dodge_until': t + back + M5_DODGE_SEC,
                        'side': side, 'target': target}
            if M5_BACK_SEC_P <= 0:
                no_back = True
                why += ', 후진 끔'
            elif no_back:
                why += f', {M5_BACK_MAX}회 넘어 후진 생략'
            self.log(f'[장애물] {M5_STUCK_SEC:.0f}초간 {M5_STUCK_M:.1f} m 못 감 -> 끼임: '
                     f'{"" if no_back else "후진 후 "}{"왼" if side > 0 else "오른"}쪽 ({why})')
            if no_back:
                return M5_SLOW, side * MAX_TURN, '끼임 감지 - 후진 없이 옆으로 비킴' + tail
            return M5_BACK_SPD, 0.0, '끼임 감지 - 후진 시작' + tail

        # ---- 이미 경계 밖이면: 무조건 안쪽으로 ----
        if abs(xte) > M5_HALF + M5_OUT_SLACK:
            p['sub'] = 'EDGE'
            aim = wrap(b_line - math.copysign(math.radians(50), xte))
            fwd, turn = self._steer_to(aim, M5_SLOW)
            return max(fwd, M5_SLOW * 0.8), turn, f'경계 밖 {abs(xte) - M5_HALF:.1f} m - 안쪽으로 복귀' + tail

        # ---- 경계 근처인데 뱃머리가 바깥을 향함: 회피보다 먼저 최대로 안쪽으로 ----
        out_ang = wrap(self.psi - b_line)                    # +면 선 오른쪽으로 향함
        if abs(xte) > M5_HALF - M5_EDGE_IN and out_ang * xte > 0 and abs(out_ang) > math.radians(5):
            p['sub'] = 'EDGE'
            turn = math.copysign(MAX_TURN, xte)              # xte>0(오른쪽) -> 왼쪽(+) 회전
            return M5_SLOW, turn, f'경계 {M5_HALF - abs(xte):.1f} m 앞 - 안쪽으로 꺾음' + tail

        # ---- 평소: 목표 방향에 가장 가까운 뚫린 경로, 없으면 가장 멀리 뚫린 쪽으로 밀고 감 ----
        p['sub'] = 'RUN'
        goal = b_end if along > L - 2.0 else wrap(b_line - math.atan(M5_XTE_K * xte))
        if along < p.get('pass_until', -1e9):
            goal = b_line
        guide = self._m5_guide(s_pt, e_pt, L) if (M5_ASTAR and along <= L - 2.0) else None
        if guide is not None:
            goal = guide                                     # 끝점까지 전체 길을 본 방향
        th_goal = -wrap(goal - self.psi)                     # 라이다 기준(왼쪽+)
        paths = self._m5_paths(s_pt, e_pt, th_goal, xte)
        if not paths:
            fwd, turn = self._steer_to(goal, M5_SLOW)
            return max(fwd, M5_SLOW * 0.8), turn, '후보 없음 - 목표 방향' + tail
        prev = p.get('th_prev', th_goal)

        def cost(z):
            return (abs(wrap(z[0] - th_goal)) + 0.3 * abs(wrap(z[0] - prev))
                    + M5_CLEAR_W * max(0.0, M5_CLEAR_REF - z[2]))
        free = [z for z in paths if z[1] >= M5_LOOK - 1e-6]
        free2 = [z for z in paths if z[1] >= M5_LOOK2 - 1e-6]
        if free:
            th, hit, clear = min(free, key=cost)
            mode = '직진' if abs(th) < math.radians(10) else '회피'
            spd = M5_SPEED
        elif free2:
            th, hit, clear = min(free2, key=cost)
            mode = '가까이 회피'
            spd = M5_SLOW
        else:                                                # 앞이 다 막힘: 가장 깊이 뚫린 쪽으로 밀고 들어감
            th, hit, clear = max(paths, key=lambda z: z[1] - 1.5 * abs(wrap(z[0] - th_goal)))
            mode = '밀고 감'
            spd = M5_PUSH
        near = min(z[1] for z in paths if abs(wrap(z[0] - th)) <= math.radians(10))
        if near < M5_NEAR or abs(th) > math.radians(35):
            spd = min(spd, M5_SLOW)                          # 가깝거나 많이 꺾을 때만 살짝 감속 (정지 없음)
        p['th_prev'] = th
        turn = max(-MAX_TURN, min(MAX_TURN, M5_TURN_K * th))
        return spd, turn, f'{mode} {math.degrees(th):+.0f}도 (앞 {hit:.1f} m)' + tail

    def _gate_steer(self, t, b, s_pt, e_pt):
        b2, why = self._gate_guard(t, b, s_pt, e_pt)
        fwd, turn = self._steer_to(b2, GATE_SPEED)
        return fwd, turn, b2, (' [' + ', '.join(why) + ']' if why else '')

    def _task_gate(self, t, s_pt, e_pt):
        p = self.pt
        d_end, b_end = self._dist_brg(e_pt)
        if d_end <= ARRIVE_R:
            return self._go_end(t, e_pt, NAV_SPEED)
        # --- 이미 직진 모드로 잠겼으면: 부표 안 보고 'm1e 70% + 처음 게이트 방향 30%'로 쭉 ---
        if p.get('locked'):
            b_mix = wrap(b_end + GATE_LOCK_W * wrap(p['lock_brg'] - b_end))
            fwd, turn, b_mix, gw = self._gate_steer(t, b_mix, s_pt, e_pt)
            av = self._avoid(b_mix, DANGER['gate'])
            return (*(av or (fwd, turn)), f'게이트 직진 모드 (종료점 {d_end:.1f} m)' + (' (회피)' if av else '') + gw)
        mode, aim, _, _ = gate_aim(self._fresh_dets(t), GATE_WIDTH, GATE_LEFT, GATE_RIGHT, GATE_CONE_DEG)
        if aim is not None:
            b_gate = wrap(self.psi - aim)                          # 카메라 조준각(왼쪽+) -> 절대 방위
            # 처음 잡은 게이트 방향이 m1e 방향과 20° 안이면 직진 모드로 잠금
            if abs(wrap(b_gate - b_end)) <= math.radians(GATE_LOCK_DEG):
                p['locked'] = True
                p['lock_brg'] = b_gate
                self.log(f'[항로추종] 게이트 방향 확정({math.degrees(b_gate):.0f}°, m1e와 {math.degrees(abs(wrap(b_gate-b_end))):.0f}° 차이) -> 직진 모드 잠금')
                b_mix = wrap(b_end + GATE_LOCK_W * wrap(b_gate - b_end))
                fwd, turn, b_mix, gw = self._gate_steer(t, b_mix, s_pt, e_pt)
                av = self._avoid(b_mix, DANGER['gate'])
                return (*(av or (fwd, turn)), f'게이트 직진 모드 (종료점 {d_end:.1f} m)' + (' (회피)' if av else '') + gw)
            w_ = GATE_W if mode == 'pair' else GATE_ONE_W           # 짝이면 게이트 중앙, 한쪽만이면 m1e 직선 그대로
            b_mix = wrap(b_end + w_ * wrap(b_gate - b_end))
            fwd, turn, b_mix, gw = self._gate_steer(t, b_mix, s_pt, e_pt)
            av = self._avoid(b_mix, DANGER['gate'])
            name = {'pair': '짝', 'green': '초록만', 'red': '빨강만'}[mode]
            return (*(av or (fwd, turn)), f'게이트 추종-{name} (종료점 {d_end:.1f} m)' + (' (회피)' if av else '') + gw)
        if DEPTH_GATE and t - self.t_db < 0.5:                  # 색으로 못 찾음 -> 깊이 부표 두 개 사이로
            bs = sorted([b for b in self.dbuoys if abs(b.get('angle', 0)) <= math.radians(DEPTH_FRONT_DEG)
                         and b.get('distance')], key=lambda b: b['distance'])[:4]
            left = [b for b in bs if b['angle'] > 0]
            right = [b for b in bs if b['angle'] <= 0]
            aim = None
            if left and right:
                aim = (max(left, key=lambda b: b['angle'])['angle'] + min(right, key=lambda b: b['angle'])['angle']) / 2
                how = '깊이 부표 사이'
            elif len(bs) >= 2:
                aim = (bs[0]['angle'] + bs[1]['angle']) / 2
                how = '깊이 가까운 둘 사이'
            elif len(bs) == 1:
                b = bs[0]
                off = math.atan2(GATE_WIDTH / 2, max(b['distance'], 0.5))
                aim = b['angle'] - off if b['angle'] > 0 else b['angle'] + off
                how = '깊이 부표 하나 옆으로'
            if aim is not None:
                b_gate = wrap(self.psi - aim)
                w_ = GATE_ONE_W if how == '깊이 부표 하나 옆으로' else GATE_W * 0.8
                b_mix = wrap(b_end + w_ * wrap(b_gate - b_end))
                fwd, turn, b_mix, gw = self._gate_steer(t, b_mix, s_pt, e_pt)
                av = self._avoid(b_mix, DANGER['gate'])
                return (*(av or (fwd, turn)), f'게이트 추종-{how} (종료점 {d_end:.1f} m)' + (' (회피)' if av else '') + gw)
        fwd, turn, b2, gw = self._gate_steer(t, b_end, s_pt, e_pt)    # 게이트 안 보임: 종료점 방향 + 가드
        av = self._avoid(b2, DANGER['gate'])
        return (*(av or (fwd, turn)), f'종료점까지 {d_end:.1f} m (게이트 미검출)' + (' (회피)' if av else '') + gw)

    def _hold_tick(self, t, p, zone):
        """앵커 기준 회전 없이 앞뒤로만 유지(8월 실측 방식). 조건 충족 시간을 재서 성공 여부 반환."""
        d, brg = self._dist_brg(p['anchor'])
        rel = wrap(brg - self.psi)
        turn = 0.0
        if d > HOLD_DEADBAND + 0.8:                    # 많이 벗어나면 천천히 방향 잡아 복귀
            fwd, turn = self._steer_to(brg, 0.2)
        else:
            fwd = (HOLD_PUSH_F if abs(rel) < math.pi / 2 else -HOLD_PUSH_B) if d > HOLD_DEADBAND else 0.0
        g = self._guard(0.9)
        if g:
            fwd, turn = g
        db = haversine(self.lat, self.lon, *p['buoy'])
        dz = haversine(self.lat, self.lon, *zone) if zone else 0.0
        ok = db <= 5.0 and dz <= ZONE_R
        if ok:
            p['t0'] = p['t0'] if p.get('t0') is not None else t
            held = t - p['t0']
            return fwd, turn, held >= HOLD_SEC, f'유지 중 {held:.1f}/{HOLD_SEC:.0f}초 (부표 {db:.1f} m' + (f', 구역중심 {dz:.1f} m)' if zone else ')')
        p['t0'] = None
        return fwd, turn, False, f'유지 조건 밖 (부표 {db:.1f} m' + (f', 구역중심 {dz:.1f} m)' if zone else ')') + ' - 복귀 중'

    def _task_hold(self, t, s_pt, e_pt):
        p = self.pt
        need = HOLD_COUNTS.get(self.task, 1)
        zone = self.T.get(ZONE_KEYS.get(self.task, ''), None)
        p.setdefault('done_cnt', 0)
        p.setdefault('held', [])
        p.setdefault('sub', 'SEARCH')
        if HOLD_MODE == 'zone' and zone is not None:
            need = 1
        if p['done_cnt'] >= need:
            return self._go_end(t, e_pt, NAV_SPEED, f' (유지 {need}회 완료)')
        if HOLD_MODE == 'zone' and zone is not None and p['sub'] == 'SEARCH':
            d, brg = self._dist_brg(zone)                   # 부표 4개 사각형 가운데로 천천히 진입
            if d <= ZONE_ARRIVE_R:
                br = self._brake()
                if br:
                    return br
                p.update(sub='HOLD', anchor=zone, buoy=zone, t0=None)
                self.log(f'[위치유지] 구역 중심 도착 -> {HOLD_SEC:.0f}초 유지 시작')
                return 0.0, 0.0, '구역 진입'
            g = self._guard(0.7)
            if g:
                return (*g, '구역 진입 중 부표 회피')
            spd = NAV_SPEED * (0.6 if d > 5 else 0.3)
            return (*self._steer_to(brg, spd), f'위치유지 구역 중심까지 {d:.1f} m')
        if p['sub'] == 'SEARCH':
            cands = []
            for a, r in self._clusters(max_r=HOLD_SEARCH_R, half_deg=80):
                blat, blon = project(self.lat, self.lon, wrap(self.psi - a), r)
                if all(haversine(blat, blon, *h) > SAME_BUOY_R for h in p['held']) and \
                   all(haversine(blat, blon, *v) > STRUCT_EXCLUDE_R for v in self.visited_structures):
                    if zone is None or haversine(blat, blon, *zone) < 6.0:
                        cands.append((r, a, (blat, blon)))
            if not cands:
                if zone is not None:                 # 구역 좌표가 있으면 그쪽으로
                    dz, bz = self._dist_brg(zone)
                    return (*self._steer_to(bz, NAV_SPEED * 0.6), f'위치유지 구역으로 {dz:.1f} m')
                return self._go_end(t, e_pt, NAV_SPEED * 0.7, f' (부표 탐색 {p["done_cnt"]}/{need})')
            r, a, bpos = min(cands)
            if r <= HOLD_ENTER_R:
                anchor = (self.lat, self.lon)
                if zone is not None and haversine(*anchor, *zone) > ZONE_R - 0.5:
                    if haversine(*bpos, *zone) > 1.2:  # 구역 중심이 부표와 떨어져 있으면 구역 중심
                        anchor = zone
                    else:                            # 부표가 구역 중심 근처면 부표에서 1.5 m, 배 쪽
                        anchor = project(*bpos, bearing(*bpos, self.lat, self.lon), 1.5)
                p.update(sub='HOLD', anchor=anchor, buoy=bpos, t0=None)
                self.log(f'[{TASK_NAME_KR[self.task]}] 부표 {r:.1f} m 진입 -> 앵커 고정, 유지 시작')
                return 0.0, 0.0, '앵커 고정'
            g = self._guard(1.0) if r > 1.5 else None
            if g and r > HOLD_ENTER_R + 0.5:
                return (*g, '부표 접근 중 다른 물체 회피')
            spd = NAV_SPEED * (0.6 if r > 5 else 0.35)
            fwd, turn = self._steer_to(wrap(self.psi - a), spd)
            return fwd, turn, f'부표 접근 {r:.1f} m'
        fwd, turn, done, info = self._hold_tick(t, p, zone)
        if done:
            if HOLD_MODE == 'zone' and zone is not None:
                self.visited_structures.append(zone)      # 구역 부표들 기억 -> 도킹·탐색에서 헷갈리지 않게
            p['held'].append(p['buoy'])
            p['done_cnt'] += 1
            p['sub'] = 'SEARCH'
            self.log(f'[{TASK_NAME_KR[self.task]}] {p["done_cnt"]}/{need}회 성공 ({HOLD_SEC:.0f}초 유지)')
        return fwd, turn, info

    def _dock_camera_approach(self, t):
        """도크 좌표(dock_sectors)가 없을 때: 카메라 각도만 보고 접근 (예전 방식 그대로)."""
        p = self.pt
        front = [r for a, r in self._front_points(max_r=3.0, half_deg=20)]
        near = min(front) if front else 99.0
        hits = self._fresh_dets(t, self.dock_color, self.dock_shape)
        if near <= DOCK_STOP_DIST or (hits and (hits[0].get('distance') or 99) <= DOCK_STOP_DIST):
            p.update(sub='DOCKED', t0=t, dock_pos=(self.lat, self.lon))
            self.log('[도킹] 접안 -> 정지')
            return 0.0, 0.0, '접안'
        side = [(a, r) for a, r in self._front_points(max_r=0.55, half_deg=110) if abs(a) > math.radians(35)]
        if side:
            a, _ = min(side, key=lambda x: x[1])
            return 0.12, (-0.4 if a > 0 else 0.4), '칸막이 회피'
        if hits:
            turn = max(-MAX_TURN, min(MAX_TURN, 1.2 * hits[0]['angle']))
            return DOCK_APPROACH_SPEED, turn, f'카메라 접근 (전방 {near:.1f} m)'
        return 0.0, 0.0, '목표 놓침 - 정지 대기'

    def _side_walls(self, max_r=2.0):
        """라이다로 배 왼쪽/오른쪽(55~115°)의 가장 가까운 물체까지 옆 거리."""
        L = Rr = 99.0
        angs, rngs = self._all_points()
        for a, r in zip(angs or [], rngs or []):
            if 0.05 < r < max_r and math.radians(55) <= abs(a) <= math.radians(115):
                y = abs(r * math.sin(a))
                if a > 0:
                    L = min(L, y)
                else:
                    Rr = min(Rr, y)
        return L, Rr

    def _dock_entry_brg(self, s_pt):
        """배가 도크 칸으로 들어가는 방향: 도크 줄(left-right)에 수직이고 m3s에서 도크 쪽을 향함."""
        if self.dock_heading is not None:
            return self.dock_heading
        L, C, R_ = (self.dock_sectors.get(k) for k in ('left', 'center', 'right'))
        pts = [v for v in (L, C, R_) if v is not None]
        if not pts:
            return self.psi
        cen = (sum(v[0] for v in pts) / len(pts), sum(v[1] for v in pts) / len(pts))
        ref = bearing(*s_pt, *cen)
        if len(pts) < 2:
            return ref
        a, b = (L, R_) if (L is not None and R_ is not None) else (pts[0], pts[-1])
        line = bearing(*a, *b)
        return min((wrap(line + math.pi / 2), wrap(line - math.pi / 2)), key=lambda x: abs(wrap(x - ref)))

    def _task_dock(self, t, s_pt, e_pt):
        if M3_MODE == 'old':
            return self._task_dock_old(t, s_pt, e_pt)
        return self._task_dock_color(t, s_pt, e_pt)

    def _task_dock_old(self, t, s_pt, e_pt):
        """기존 방식: 세 도크(색+모양) 중 지정된 걸 평균 각도로 좌/중/우 판정 -> 그 위치로 이동."""
        p = self.pt
        p.setdefault('sub', 'SEARCH')
        p.setdefault('hist', [])
        if p['sub'] == 'SEARCH':
            br = self._brake()
            if br:
                return br
            # 먼저 보이는 표식(도크)들 전체를 화면 정중앙에 오도록 맞춰 선다 (세 칸을 정면에서 보기)
            marks = self._near_docks(self._not_visited([d for d in self._fresh_dets(t) if d.get('shape') in ('triangle', 'square', 'circle', 'cross')]))
            if marks:
                mean_all = sum(d['angle'] for d in marks) / len(marks)
                if abs(mean_all) > 0.15:
                    turn = max(-0.35, min(0.35, 0.8 * mean_all))
                    return 0.0, turn, f'도크 전체를 정면에 맞추는 중 ({math.degrees(mean_all):+.0f}°)'
            if self.dock_at and p.get('sub') == 'SEARCH':            # 목표 칸을 직접 지정받음 -> 카메라 판단 생략
                sec = self.dock_at
                sec_pt = self.dock_sectors.get(sec)
                if sec_pt is not None:
                    entry_brg = self._dock_entry_brg(s_pt)          # 도크 줄에 수직인 진입 방향
                    ep = project(*sec_pt, wrap(entry_brg + math.pi), DOCK_ENTRY_OFFSET)
                    p.update(sub='APPROACH', sector=sec, entry_brg=entry_brg, entry_pt=ep, entry_pt0=ep)
                    self.log(f'[도킹] 지정 칸 {sec} -> 카메라 판단 생략하고 진입')
                    return 0.0, 0.0, f'{sec} 칸 지정'
            waited = t - p.setdefault('t_search', t)
            if waited > DOCK_GIVEUP_SEC:                  # 끝까지 못 찾음 -> 도킹 포기하고 다음 미션
                p['sub'] = 'EXIT'
                self.log(f'[도킹] {DOCK_GIVEUP_SEC:.0f}초 동안 목표 도크를 못 찾음 -> 포기하고 m3e로')
                return 0.0, 0.0, '도킹 포기'
            if waited > DOCK_SEARCH_SEC and not p.get('color_only'):
                p['color_only'] = True                     # 모양 인식이 불안정할 때: 색만으로 찾기
                p['hist'] = []
                self.log(f'[도킹] {DOCK_SEARCH_SEC:.0f}초 동안 색+모양으로 못 찾음 -> 모양은 무시하고 색({self.dock_color})만으로 찾기')
            shape = None if (p.get('color_only') or DOCK_MATCH == 'color') else self.dock_shape
            hits = self._near_docks(self._not_visited(self._fresh_dets(t, self.dock_color, shape)))
            p['hist'].append(hits[0]['angle'] if hits else None)
            p['hist'] = p['hist'][-DOCK_CONFIRM_WIN:]
            got = [a for a in p['hist'] if a is not None]
            if len(got) >= DOCK_CONFIRM_CNT:
                mean = sum(got) / len(got)
                sector = 'left' if mean > DOCK_SECTOR_RAD else ('right' if mean < -DOCK_SECTOR_RAD else 'center')
                sec_pt = self.dock_sectors.get(sector)
                center_pt = self.dock_sectors.get('center') or sec_pt
                if sec_pt is not None and center_pt is not None:
                    # 정면 기준선: 지금 위치 -> 가운데 도크 방향. 세 칸 모두 이 '정면 방향'으로 똑바로 들어가도록
                    entry_brg = self._dock_entry_brg(s_pt)
                    entry_pt = project(*sec_pt, wrap(entry_brg + math.pi), DOCK_ENTRY_OFFSET)
                    p['entry_brg'], p['entry_pt'] = entry_brg, entry_pt
                p.update(sub='APPROACH', sector=sector)
                how = '색만' if p.get('color_only') else f'{self.dock_color} {self.dock_shape}'
                self.log(f'[도킹] 목표({how}) 확정 -> {sector} 도크')
                return 0.0, 0.0, f'{sector} 도크 확정'
            d, brg = self._dist_brg(s_pt)            # 시작점 근처에서 천천히 돌며 탐색
            if d > 2.0:
                return (*self._steer_to(brg, 0.2), '탐색 중 위치 복귀')
            if hits:
                return 0.0, 0.0, f'목표 도크 확인 중 ({len(got)}/{DOCK_CONFIRM_CNT})'
            c_pt = self.dock_sectors.get('center')
            if not marks and c_pt is not None:      # 도크 좌표를 알면: 아무것도 안 보일 때 도크 쪽으로 먼저 돌아봄
                e = wrap(bearing(self.lat, self.lon, *c_pt) - self.psi)
                if abs(e) > math.radians(20):
                    return 0.0, max(-0.45, min(0.45, -1.2 * e)), f'도크 방향으로 회전 ({math.degrees(e):+.0f}°)'
            return 0.0, SEARCH_TURN * 0.6, f'목표 도크 탐색 ({len(got)}/{DOCK_CONFIRM_CNT}, {waited:.0f}초)'
        if p['sub'] == 'APPROACH':                   # 진입선 앞(entry_pt)까지 일반 이동 -> 그다음 직선 진입(INLINE)
            sec_pt = self.dock_sectors.get(p['sector'])
            entry_pt = p.get('entry_pt')
            p.setdefault('entry_pt0', entry_pt)
            if entry_pt is None:                      # dock_sectors 좌표가 없을 때의 예전 방식(카메라만으로 접근)
                return self._dock_camera_approach(t)
            # 목표 색 표식이 보이면 그 위치로 진입선을 다시 잡음 (도크가 좌표와 어긋나도 표식 기준으로)
            for h in self._fresh_dets(t, self.dock_color):
                dist_ = h.get('distance')
                if not dist_ or dist_ > 12.0:
                    continue
                mk = project(self.lat, self.lon, wrap(self.psi - h['angle']), dist_)
                new_entry = project(*mk, wrap(p['entry_brg'] + math.pi), DOCK_MARK_TO_ENTRY)
                if haversine(*new_entry, *p['entry_pt0']) <= DOCK_REAIM_MAX:
                    n_ = p.get('reaim_n', 0)
                    if n_ == 0:
                        self.log(f'[도킹] 목표 표식 보임 -> 진입선을 표식 기준으로 다시 잡음 (좌표와 {haversine(*new_entry, *p["entry_pt0"]):.1f} m 차이)')
                    w_ = 1.0 / (n_ + 1)                       # 여러 번 본 평균
                    p['entry_pt'] = (p['entry_pt'][0] * (1 - w_) + new_entry[0] * w_, p['entry_pt'][1] * (1 - w_) + new_entry[1] * w_)
                    p['reaim_n'] = min(n_ + 1, 20)
                    entry_pt = p['entry_pt']
                break
            done, cmd, d = self._goto(entry_pt, DOCK_APPROACH_SPEED, radius=DOCK_ARRIVE_R)
            if not done and t - p.setdefault('t_app', t) > DOCK_APPROACH_MAX:
                self.log(f'[도킹] 진입선 접근 {DOCK_APPROACH_MAX:.0f}초 초과(남은 {d:.1f} m) -> 여기서 직선 진입')
                done = True
            if done:
                if self.dock_at:                          # 칸을 사람이 지정했으면 재확인 없이 바로 직선 진입
                    p['sub'] = 'INLINE'
                    self.log(f'[도킹] 진입선 도착 -> 지정 칸({p["sector"]})으로 바로 진입')
                    return 0.0, 0.0, '정면 진입 시작'
                p.update(sub='VERIFY', t_v=t, v_hist=[])
                self.log('[도킹] 진입선 도착 -> 목표가 정면에 있는지 재확인')
                return 0.0, 0.0, '진입선 도착'
            g = None if DOCK_NO_AVOID else self._guard(DOCK_GUARD_R)
            return (*(g or cmd), f'진입선으로 {d:.1f} m' + (' (근접 회피)' if g else ''))
        if p['sub'] == 'VERIFY':                      # 진입 직전: 정면으로 돌아서 목표가 정말 이 칸인지 확인
            br = self._brake()
            if br:
                p['t_v'] = t
                return br
            e = wrap(p['entry_brg'] - self.psi)
            if abs(e) > math.radians(10) and not p.get('aligned'):
                p['t_v'] = t                              # 정렬이 끝난 뒤부터 확인 시간을 잼
                return 0.0, max(-0.4, min(0.4, -1.2 * e)), '진입 방향으로 정렬'
            p['aligned'] = True
            shape = None if (p.get('color_only') or DOCK_MATCH == 'color') else self.dock_shape
            hits = self._near_docks(self._not_visited(self._fresh_dets(t, self.dock_color, shape)))
            if hits:
                p['v_hist'].append(wrap(self.psi - hits[0]['angle']))   # 목표의 절대 방위로 저장
            if t - p['t_v'] < DOCK_VERIFY_SEC:
                return 0.0, 0.0, f'목표 재확인 중 ({len(p["v_hist"])}회 봄)'
            secs = {k: v for k, v in self.dock_sectors.items() if v is not None}
            if len(p['v_hist']) >= 3 and len(secs) >= 2 and not p.get('reverified'):
                obs = math.atan2(sum(math.sin(x) for x in p['v_hist']), sum(math.cos(x) for x in p['v_hist']))
                err = {k: abs(wrap(obs - bearing(self.lat, self.lon, *v))) for k, v in secs.items()}
                best = min(err, key=err.get)
                if best != p['sector'] and err[p['sector']] - err[best] > math.radians(8):
                    p['reverified'] = True
                    p['sector'] = best
                    p['entry_pt'] = project(*secs[best], wrap(p['entry_brg'] + math.pi), DOCK_ENTRY_OFFSET)
                    p.update(sub='APPROACH', aligned=False)
                    self.log(f'[도킹] 재확인: 목표가 {best} 칸 방향에 보임 -> {best} 칸으로 변경')
                    return 0.0, 0.0, '목표 칸 변경'
            p['sub'] = 'INLINE'
            self.log(f'[도킹] 재확인 완료({len(p["v_hist"])}회 봄) -> {p["sector"]} 칸으로 정면 진입')
            return 0.0, 0.0, '정면 진입 시작'
        if p['sub'] == 'INLINE':                      # entry_brg 방향으로만 똑바로 직진 (회전 없음)
            sec_pt = self.dock_sectors.get(p['sector'])
            d = haversine(self.lat, self.lon, *sec_pt)
            if t - p.setdefault('t_in', t) > DOCK_INLINE_MAX:
                p.update(sub='DOCKED', t0=t, dock_pos=(self.lat, self.lon))
                self.log(f'[도킹] 정면 진입 {DOCK_INLINE_MAX:.0f}초 초과 -> 여기서 정지 후 후진 이탈')
                return 0.0, 0.0, '진입 시간 초과'
            if not p.get('lined'):                      # 진입 전에 멈춰서 칸 정면 방향으로 먼저 정렬 (비스듬히 들어가면 칸막이에 닿음)
                br = self._brake()
                if br:
                    p['t_in'] = t
                    return br
                e = wrap(p['entry_brg'] - self.psi)
                if abs(e) > math.radians(8) and t - p['t_in'] < 12.0:
                    return 0.0, max(-DOCK_TURN_SPEED, min(DOCK_TURN_SPEED, -1.2 * e)), f'칸 정면으로 정렬 ({math.degrees(e):+.0f}°)'
                p['lined'] = True
                p['t_in'] = t
            front = [r for a, r in self._front_points(max_r=3.0, half_deg=15)]
            near = min(front) if front else 99.0
            # 목표 색 표식이 진입 방향 ±30° 안에 보이면 그 표식을 보고 조향 (도크가 파도에 밀려도 따라감)
            marks = [h for h in self._fresh_dets(t, self.dock_color)
                     if abs(wrap(wrap(self.psi - h['angle']) - p['entry_brg'])) < math.radians(30)]
            mk = min(marks, key=lambda h: h.get('distance') or 99.0) if marks else None
            mk_d = (mk.get('distance') or 99.0) if mk else 99.0
            xte, along = self._xte(self.lat, self.lon, p['entry_pt'], project(*p['entry_pt'], p['entry_brg'], 5.0))   # (다시 잡은) 진입선 기준 옆 어긋남 / 진행 거리
            sL, sR = self._side_walls(DOCK_SIDE_MAX + 0.6)
            inside = sL < DOCK_SIDE_MAX and sR < DOCK_SIDE_MAX                         # 양옆에 벽 = 칸 안
            why = None
            if mk_d <= DOCK_MARK_STOP:                                                # 목표 표식(뒷벽)이 1 m 안 = 깊숙이 (라이다가 낮은 벽을 못 봐도 멈춤)
                why = f'목표 표식 {mk_d:.1f} m' + (f' + 양옆 벽 {sL:.1f}/{sR:.1f} m' if inside else '')
            elif inside and near <= DOCK_DEEP_FRONT:
                why = f'칸 안(양옆 벽 {sL:.1f}/{sR:.1f} m) + 앞 벽 {near:.1f} m'
            elif near <= DOCK_STOP_DIST:
                why = f'앞 벽 {near:.2f} m (안전 정지)'
            elif along >= DOCK_ENTRY_OFFSET + DOCK_EXTRA_MAX:
                why = f'칸 좌표를 {DOCK_EXTRA_MAX:.1f} m 지나도 칸 안이 안 잡힘 (안전 정지)'
            if why:
                p.update(sub='DOCKED', t0=t, dock_pos=(self.lat, self.lon))
                self.log(f'[도킹] 접안 -> 정지 ({why})')
                return 0.0, 0.0, '접안'
            if mk:
                aim = wrap(self.psi - mk['angle'])
                aim = wrap(p['entry_brg'] + max(-math.radians(25), min(math.radians(25), wrap(aim - p['entry_brg']))))
                fwd, turn = self._steer_to(aim, DOCK_APPROACH_SPEED)
                return fwd, turn, f'표식 보고 진입 (표식 {mk_d:.1f} m, 좌표상 {d:.1f} m, 전방 {near:.1f} m, 양옆 {sL:.1f}/{sR:.1f})'
            aim = wrap(p['entry_brg'] - max(-math.radians(20), min(math.radians(20), math.atan2(xte, 2.0))))   # 진입선 위로 되돌아오게
            fwd, turn = self._steer_to(aim, DOCK_APPROACH_SPEED)
            return fwd, turn, f'정면 직진 (목표까지 {d:.1f} m, 전방 {near:.1f} m, 양옆 {sL:.1f}/{sR:.1f})'
        if p['sub'] == 'DOCKED':
            if t - p['t0'] >= DOCK_HOLD_SEC:
                self.visited_structures.append(p['dock_pos'])   # 도크 위치 기억
                for v in self.dock_sectors.values():
                    if v is not None:
                        self.visited_structures.append(v)
                p.update(sub='TURNOUT', t0=t)
                self.log(f'[도킹] {DOCK_HOLD_SEC:.0f}초 정지 완료 -> 제자리 회전해서 나갈 방향 보기')
            return 0.0, 0.0, f'도킹 정지 {t - p["t0"]:.1f}/{DOCK_HOLD_SEC:.0f}초'
        if p['sub'] == 'TURNOUT':                     # 제자리 회전: 뱃머리를 칸 입구(들어온 반대 방향) 쪽으로
            b_out = wrap(p['entry_brg'] + math.pi) if p.get('entry_brg') is not None else self._dist_brg(e_pt)[1]
            e = wrap(b_out - self.psi)
            if abs(e) < math.radians(15) or (t - p['t0']) > 15.0:
                p.update(sub='OUT', t0=t, b_out=b_out)
                self.log('[도킹] 회전 완료 -> 칸 축을 따라 전진으로 빠져나가기')
                return 0.0, 0.0, '회전 완료'
            return 0.0, max(-DOCK_TURN_SPEED, min(DOCK_TURN_SPEED, -1.2 * e)), f'나갈 방향으로 회전 ({math.degrees(e):+.0f}°)'
        if p['sub'] == 'OUT':                         # 칸 축 방향으로 DOCK_BACK_CLEAR 만큼 똑바로 나감
            d_out = haversine(self.lat, self.lon, *p['dock_pos'])
            if d_out >= DOCK_BACK_CLEAR or (t - p['t0']) > 15.0:
                p['sub'] = 'EXIT'
                self.log(f'[도킹] 도크 밖으로 나옴 ({d_out:.1f} m) -> 다음 지점 이동')
                return 0.0, 0.0, '이탈 완료'
            xte, _ = self._xte(self.lat, self.lon, p['dock_pos'], project(*p['dock_pos'], p['b_out'], 5.0))
            aim = wrap(p['b_out'] - max(-math.radians(20), min(math.radians(20), math.atan2(xte, 2.0))))
            fwd, turn = self._steer_to(aim, DOCK_APPROACH_SPEED)
            return fwd, turn, f'칸에서 나가는 중 ({d_out:.1f}/{DOCK_BACK_CLEAR:.1f} m)'
        if p['sub'] == 'BACK':
            d_in = haversine(self.lat, self.lon, *p['dock_pos'])
            if d_in >= DOCK_BACK_CLEAR or (t - p['t0']) > DOCK_BACK_MAX_SEC:
                p['sub'] = 'EXIT'
                self.log(f'[도킹] 도크 밖으로 후진 완료 ({d_in:.1f} m) -> 다음 지점 이동')
                return 0.0, 0.0, '후진 완료'
            g = self._guard(0.5)              # 후진 중에도 바로 옆 기둥은 피함(살짝만)
            if g:
                return -0.2, g[1] * 0.4, '후진 중 옆 기둥 보정'
            return -0.25, 0.0, f'후진 이탈 중 ({d_in:.1f}/{DOCK_BACK_CLEAR:.1f} m)'
        if p['sub'] == 'EXIT':                # 도크를 완전히 빠져나온 뒤에만 회피를 켜고 다음 지점으로
            done, cmd, d = self._goto(e_pt, NAV_SPEED, radius=ARRIVE_R)
            if done:
                self._next_task(t)
                return 0.0, 0.0, '종료점 도착'
            av = self._avoid(bearing(self.lat, self.lon, *e_pt), DOCK_EXIT_DANGER)
            return (*(av or cmd), f'종료점까지 {d:.1f} m' + (' (회피)' if av else ''))
        return self._go_end(t, e_pt, NAV_SPEED)

    # ================= 미션3 색 기반 ㄴ자 도킹 (11/14 회의안) =================
    def _m3_wb(self):
        """도크 판단용 5도 칸 거리 배열 (배 몸통 M3_WALL_MIN 미만 제거). 없으면 None."""
        if getattr(self, 'bins', None) is None or self.t_now - self.t_scan > 1.0:
            return None
        return [None if (b is None or b < M3_WALL_MIN) else b for b in self.bins]

    def _m3_near(self, wb, lo_deg, hi_deg):
        if wb is None:
            return None
        k0 = max(0, min(71, int((lo_deg + 180.0) / 5.0)))
        k1 = max(0, min(71, int((hi_deg + 180.0) / 5.0)))
        v = [wb[k] for k in range(k0, k1 + 1) if wb[k] is not None]
        return min(v) if v else None

    def _m3_enclosed(self, wb):
        """+-90도 18칸 중 M3_ENC_R 안에 벽이 있는 칸의 비율."""
        if wb is None:
            return 0.0
        hit = 0
        for k in range(18):
            v = [x for x in (wb[18 + k * 2], wb[19 + k * 2]) if x is not None]
            if v and min(v) <= M3_ENC_R:
                hit += 1
        return hit / 18.0

    def _m3_slot(self, wb, cam_a):
        """도크 벽보다 깊이 들어간 틈(=칸)의 가운데 각도와 폭. 없으면 None."""
        if not M3_USE_SLOT or wb is None:
            return None
        vals = [wb[k] for k in range(26, 47) if wb[k] is not None]   # -50 ~ +50도
        if len(vals) < 5:
            return None
        wall = min(vals)
        if wall > M3_SLOT_LOOK:
            return None
        thr = wall + M3_SLOT_DEEP
        runs, cur = [], None
        for k in range(26, 47):
            d = wb[k]
            if (d is None) or (d > thr):               # 점이 없거나 더 멀면 '안쪽'
                cur = [k, k] if cur is None else [cur[0], k]
            else:
                if cur:
                    runs.append(cur)
                cur = None
        if cur:
            runs.append(cur)
        best = None
        for a, b in runs:
            w = (b - a + 1) * 5.0
            if w < M3_SLOT_MIN_DEG:
                continue
            c = math.radians((a + b) / 2.0 * 5.0 - 180.0 + 2.5)
            key = abs(wrap(c - cam_a))                 # 카메라가 본 쪽에 가장 가까운 틈
            if best is None or key < best[0]:
                best = (key, c, w)
        return (best[1], best[2]) if best else None

    def _m3_ahead(self, wb, max_r):
        """뱃머리 정면으로 선체 폭 통로를 그었을 때 그 안에서 가장 가까운 점의 전방거리. 없으면 None."""
        if wb is None:
            return None
        best = None
        for k in range(26, 47):
            d = wb[k]
            if d is None:
                continue
            a = math.radians(k * 5 - 180 + 2.5)
            x, y = d * math.cos(a), d * math.sin(a)    # x 전방, y 왼쪽
            if x <= 0.05 or x > max_r:
                continue
            if abs(y) <= M3_BOAT_HALF and (best is None or x < best):
                best = x
        return best

    def _m3_center(self, wb):
        """칸 안이면 좌우 벽 거리 차로 중앙 유지 보정값."""
        L = self._m3_near(wb, 35, 110)
        R_ = self._m3_near(wb, -110, -35)
        if L is None or R_ is None or L > M3_WALL_SEE or R_ > M3_WALL_SEE:
            return 0.0, ''
        c = max(-M3_WALL_MAX, min(M3_WALL_MAX, M3_WALL_KP * (R_ - L)))
        return -c, f' 중앙유지({L:.1f}/{R_:.1f})'

    def _m3_target(self, t):
        """목표 색(+모양) 탐지 중 가까운 것 우선, 거리 없으면 큰 것. (각도[왼쪽+], 거리 or None)."""
        shape = self.dock_shape if (DOCK_MATCH != 'color' and self.dock_shape) else None
        best = None
        for d in self._fresh_dets(t, self.dock_color, shape):
            a = float(d.get('angle', 0.0))
            if abs(a) > math.radians(M3_VIEW_DEG):
                continue
            dist = d.get('distance')
            dist = float(dist) if dist not in (None, '', 'None') else None
            area = float(d.get('area') or 0.0)
            key = (dist if dist is not None else 99.0, -area)
            if best is None or key < best[0]:
                best = (key, (a, dist))
        return best[1] if best else None

    def _m3_next_search(self, p, why):
        if p['sub'] == 'LOOK':
            p['sweep_from'], p['sweep_leg'] = None, 0
            p['sub'], p['t_sub'] = 'SWEEP', self.t_now
            self.log(f'[도킹] {why} -> 좌우로 둘러본다')
        elif p['sub'] == 'SWEEP':
            if p.get('ntry', 0) >= M3_TRIES:
                p['sub'], p['t_sub'] = 'EXIT', self.t_now
                self.log(f'[도킹] {M3_TRIES}번 찾아도 {self.dock_color} 안 보임 -> 포기하고 m3e로')
            else:
                p['ntry'] = p.get('ntry', 0) + 1
                p['sub'], p['t_sub'] = 'CREEP', self.t_now
                self.log(f'[도킹] {why} -> {p["ntry"]}/{M3_TRIES}번째 조금 전진 후 재탐색')
        else:
            p['sub'], p['t_sub'] = 'LOOK', self.t_now
            self.log(f'[도킹] {why} -> 다시 정면에서 찾기')

    def _m3_plan_l(self, p):
        """모은 목표 위치로 ㄴ자(가로 y, 세로 x)와 모서리 지점을 계산."""
        n = len(p['meas'])
        lat = sum(v[0] for v in p['meas']) / n
        lon = sum(v[1] for v in p['meas']) / n
        d = haversine(self.lat, self.lon, lat, lon)
        rel = wrap(bearing(self.lat, self.lon, lat, lon) - p['entry'])    # +면 진입축 오른쪽
        p['run_x'] = d * math.cos(rel)
        p['lane_y'] = d * math.sin(rel)
        p['tgt_abs'] = (lat, lon)
        p['corner'] = project(self.lat, self.lon, wrap(p['entry'] + math.pi / 2), p['lane_y'])
        self.log(f'[도킹/ㄴ자] 목표까지 {d:.1f} m, 진입축 기준 {math.degrees(rel):+.0f}도 -> '
                 f'가로 {abs(p["lane_y"]):.1f} m {"오른쪽" if p["lane_y"] > 0 else "왼쪽"}, 세로 {p["run_x"]:.1f} m')
        if abs(p['lane_y']) < M3_LANE_MIN:
            p['sub'], p['t_sub'] = 'FACE', self.t_now
            self.log(f'[도킹] 가로 {abs(p["lane_y"]):.1f} m 뿐 - 가로 이동 건너뜀')
        elif p['run_x'] < 1.0:
            p['sub'], p['t_sub'] = 'ALIGN', self.t_now
            self.log(f'[도킹] 세로 {p["run_x"]:.1f} m 뿐 - 이미 거의 붙음, 직접 추종')
        else:
            p['sub'], p['t_sub'] = 'LANE', self.t_now
            self.log(f'[도킹] 가로 {abs(p["lane_y"]):.1f} m 먼저 이동')

    def _task_dock_color(self, t, s_pt, e_pt):
        """색만 보고 칸을 찾고, ㄴ자로 수직 진입해서 선미까지 넣고, 제자리 회전으로 빠져나온다."""
        p = self.pt
        if not p.get('m3_init'):
            p.update(m3_init=True, sub='LOOK', t_sub=t, ntry=0, meas=[],
                     entry=self._dock_entry_brg(s_pt), sweep_from=None, sweep_leg=0,
                     sweep_sign=(-1.0 if str(M3_FIRST_SIDE).lower().startswith('r') else 1.0))
            self.log(f'[도킹] 색 기반 시작: 목표 {self.dock_color}, 진입축 {round(math.degrees(p["entry"])) % 360:.0f}도, '
                     f'먼저 볼 쪽 {"오른쪽" if p["sweep_sign"] < 0 else "왼쪽"}, '
                     f'{"ㄴ자" if M3_LSHAPE else "직접 추종"}')
        sub, pe = p['sub'], t - p['t_sub']
        wb = self._m3_wb()
        fr = self._m3_near(wb, -15, 15)
        tg = self._m3_target(t)
        enc = self._m3_enclosed(wb)

        def found(where):
            if M3_LSHAPE and tg[1] is not None:
                p['meas'] = []
                p['sub'], p['t_sub'] = 'MEAS', t
                self.log(f'[도킹] {where} {self.dock_color} 발견 {math.degrees(tg[0]):+.0f}도, {tg[1]:.1f} m - 위치 확정')
            else:
                p['sub'], p['t_sub'] = 'ALIGN', t
                why = '' if M3_LSHAPE else ' (ㄴ자 끔)'
                self.log(f'[도킹] {where} {self.dock_color} 발견 {math.degrees(tg[0]):+.0f}도{why}')

        # ---- 정면에서 바로 보기 ----
        if sub == 'LOOK':
            if tg:
                found('정면에서')
                return 0.0, 0.0, '목표 발견'
            if pe > M3_LOOK_SEC:
                self._m3_next_search(p, f'정면 {M3_LOOK_SEC:.0f}초 안 보임')
                return 0.0, 0.0, '재탐색'
            return 0.0, 0.0, f'{self.dock_color} 정면에서 찾는 중 {pe:.1f}/{M3_LOOK_SEC:.0f}초'

        # ---- 좌우로 돌려가며 보기 (먼저 볼 쪽부터) ----
        if sub == 'SWEEP':
            if tg:
                found('둘러보다')
                return 0.0, 0.0, '목표 발견'
            if p['sweep_from'] is None:
                p['sweep_from'] = self.psi
            moved = abs(wrap(self.psi - p['sweep_from']))
            sw = math.radians(M3_SWEEP_DEG)
            legs = (sw, 2 * sw, 2 * sw)                  # 먼저 쪽 60 -> 반대 120 -> 원위치 120
            if p['sweep_leg'] >= len(legs):
                self._m3_next_search(p, '좌우 다 봐도 안 보임')
                return 0.0, 0.0, '재탐색'
            if moved >= legs[p['sweep_leg']]:
                p['sweep_leg'] += 1
                p['sweep_from'] = self.psi
                p['sweep_sign'] *= -1.0
                return 0.0, 0.0, f'둘러보기 {p["sweep_leg"]}/3 방향 전환'
            return (0.0, M3_FIND_TURN * p['sweep_sign'],
                    f'{"오른쪽" if p["sweep_sign"] < 0 else "왼쪽"}으로 둘러보는 중 '
                    f'{math.degrees(moved):.0f}/{math.degrees(legs[p["sweep_leg"]]):.0f}도')

        # ---- 조금 전진 ----
        if sub == 'CREEP':
            if tg:
                found('전진 중')
                return 0.0, 0.0, '목표 발견'
            if fr is not None and fr < 1.5:
                p['sub'], p['t_sub'] = 'LOOK', t
                return 0.0, 0.0, f'앞 {fr:.1f} m 막힘 - 전진 중단'
            if pe > M3_CREEP_SEC:
                p['sub'], p['t_sub'] = 'LOOK', t
                return 0.0, 0.0, '조금 전진 끝 - 다시 찾기'
            return M3_CREEP_SPD, 0.0, f'조금 전진 {pe:.1f}/{M3_CREEP_SEC:.0f}초'

        # ---- 목표 절대 위치 확정 ----
        if sub == 'MEAS':
            if tg and tg[1] is not None:
                p['meas'].append(project(self.lat, self.lon, wrap(self.psi - tg[0]), tg[1]))
            if pe > M3_MEAS_SEC:
                if len(p['meas']) >= M3_MEAS_MIN:
                    self._m3_plan_l(p)
                else:
                    p['sub'], p['t_sub'] = 'ALIGN', t
                    self.log(f'[도킹] 거리값이 {len(p["meas"])}개뿐 - ㄴ자 포기, 직접 추종')
                return 0.0, 0.0, 'ㄴ자 계산'
            return 0.0, 0.0, f'목표 위치 확정 중 ({len(p["meas"])}개, {pe:.1f}/{M3_MEAS_SEC:.1f}초)'

        # ---- 가로 이동: 목표를 진입축 정면에 세우는 모서리로 ----
        if sub == 'LANE':
            done, cmd, d = self._goto(p['corner'], M3_LANE_SPD, radius=M3_LANE_R)
            if fr is not None and fr < 1.2:
                p['sub'], p['t_sub'] = 'FACE', t
                self.log(f'[도킹] 앞 {fr:.1f} m 막힘 - 가로 이동 중단')
                return 0.0, 0.0, '가로 이동 중단'
            if done or pe > 60.0:
                p['sub'], p['t_sub'] = 'FACE', t
                self.log(f'[도킹] 모서리 도착 ({d:.1f} m) - 진입축으로 정렬')
                return 0.0, 0.0, '모서리 도착'
            return (*cmd, f'가로 이동 중, 모서리까지 {d:.1f} m')

        # ---- 진입축 방향으로 제자리 회전 ----
        if sub == 'FACE':
            e = wrap(p['entry'] - self.psi)
            if abs(e) <= math.radians(M3_FACE_TOL):
                p['sub'], p['t_sub'] = 'GO', t
                self.log(f'[도킹] 진입축 정렬 완료 ({math.degrees(e):+.0f}도) - 세로 직진')
                return 0.0, 0.0, '정렬 완료'
            if pe > M3_ROT_MAX:
                p['sub'], p['t_sub'] = 'GO', t
                self.log(f'[도킹] {M3_ROT_MAX:.0f}초 회전해도 {math.degrees(e):+.0f}도 - 그냥 전진')
                return 0.0, 0.0, '정렬 포기'
            turn = max(-0.55, min(0.55, -1.3 * e))
            if abs(turn) < 0.38:
                turn = 0.38 if turn > 0 else -0.38
            return 0.0, turn, f'진입축으로 회전 {math.degrees(e):+.0f}도'

        # ---- 정면 정렬 (ㄴ자 안 쓸 때) ----
        if sub == 'ALIGN':
            if tg is None:
                if pe > 3.0:
                    p['sub'], p['t_sub'] = 'LOOK', t
                    return 0.0, 0.0, '정렬 중 목표 놓침'
                return 0.0, 0.0, '목표 놓침 - 잠깐 대기'
            if abs(tg[0]) <= math.radians(M3_ALIGN_TOL):
                p['sub'], p['t_sub'] = 'GO', t
                self.log(f'[도킹] 정면 정렬 완료 ({math.degrees(tg[0]):+.0f}도)')
                return 0.0, 0.0, '정렬 완료'
            turn = max(-0.45, min(0.45, 1.4 * tg[0]))
            return 0.0, turn, f'정렬 중 {math.degrees(tg[0]):+.0f}도'

        # ---- 세로 직진: 카메라 + 라이다 칸 틈으로 조준. 180도 닫히면 깊이 넣기 ----
        if sub == 'GO':
            cam_a = tg[0] if tg else 0.0
            slot = self._m3_slot(wb, cam_a)
            if enc >= M3_ENC_RATIO:
                p['psi_in'] = self.psi
                p['sub'], p['t_sub'] = 'DEEP', t
                self.log(f'[도킹] +-90도 중 {enc * 100:.0f}% 가 벽 - 칸 안, {M3_DEEP_SEC:.1f}초 더 넣는다')
                return 0.0, 0.0, '칸 안 진입'
            if tg is None and slot is None and pe > 4.0 and (fr is None or fr > 2.5):
                p['sub'], p['t_sub'] = 'LOOK', t
                self.log('[도킹] 전진 중 목표도 칸도 안 보임 -> 다시 찾기')
                return 0.0, 0.0, '목표 상실'
            aim = cam_a
            src = f'카메라 {math.degrees(cam_a):+.0f}도' if tg else '목표 안 보임'
            if slot is not None and (tg is None or abs(wrap(slot[0] - cam_a)) <= math.radians(30)):
                aim = slot[0]
                src = f'칸 틈 {math.degrees(slot[0]):+.0f}도(폭 {slot[1]:.0f}도)'
            d_ = tg[1] if (tg and tg[1] is not None) else (fr if fr else 9.0)
            fwd = M3_SP_FAR if d_ > 3.0 else (M3_SP_MID if d_ > 1.8 else M3_SP_NEAR)
            turn = max(-M3_TRACK_MAX, min(M3_TRACK_MAX, M3_TRACK_KP * aim))
            cf, cw = self._m3_center(wb)
            turn += cf
            info = f'세로 진입 ({src}, 앞 {("%.2f" % fr) if fr else "-"} m, 벽 {enc * 100:.0f}%)' + cw
            blk = self._m3_ahead(wb, M3_GUARD_FRONT)          # 칸막이 박기 보험
            if blk is not None and enc < 0.5:
                if slot is not None:
                    to = slot[0]
                else:
                    oL = self._m3_near(wb, 20, 70) or 99.0
                    oR = self._m3_near(wb, -70, -20) or 99.0
                    to = math.radians(25) if oL >= oR else math.radians(-25)
                fwd = 0.0 if blk < M3_GUARD_HARD else min(fwd, M3_SP_NEAR * 0.6)
                turn = max(-M3_GUARD_TURN, min(M3_GUARD_TURN, 1.6 * to))
                info = (f'[보험] 정면 통로 {blk:.2f} m 막힘 -> '
                        f'{"칸 틈" if slot else "넓은 쪽"} {math.degrees(to):+.0f}도로 돌림 (전진 {fwd:.2f})')
            return fwd, turn, info

        # ---- 선미까지 넣기: 거리 안 보고 시간으로 ----
        if sub == 'DEEP':
            if pe > M3_DEEP_SEC:
                p['sub'], p['t_sub'] = 'HOLD', t
                self.log(f'[도킹] {M3_DEEP_SEC:.1f}초 전진 완료 - 접안')
                return 0.0, 0.0, '접안'
            cf, cw = self._m3_center(wb)
            return M3_DEEP_SPD, cf, f'선미까지 넣는 중 {pe:.1f}/{M3_DEEP_SEC:.1f}초' + cw

        # ---- 정지 유지 ----
        if sub == 'HOLD':
            if pe > M3_HOLD_SEC:
                p['sub'], p['t_sub'] = 'ROT', t
                self.log(f'[도킹] {M3_HOLD_SEC:.0f}초 정지 완료 - 제자리 회전해서 칸 밖을 본다')
                return 0.0, 0.0, '정지 완료'
            return 0.0, 0.0, f'접안 정지 유지 {pe:.1f}/{M3_HOLD_SEC:.0f}초'

        # ---- 제자리 회전: 칸 밖(들어온 방향 반대). 후진 안 함 ----
        if sub == 'ROT':
            base = p.get('psi_in', p['entry'])
            e = wrap(wrap(base + math.pi) - self.psi)
            if abs(e) <= math.radians(M3_ROT_TOL) or pe > M3_ROT_MAX:
                p['sub'], p['t_sub'] = 'CLEAR', t
                self.log(f'[도킹] 칸 밖 방향 정렬 ({math.degrees(e):+.0f}도) - 전진으로 빠져나감')
                return 0.0, 0.0, '회전 완료'
            turn = max(-0.55, min(0.55, -1.2 * e))
            if abs(turn) < 0.40:
                turn = 0.40 if turn > 0 else -0.40
            return 0.0, turn, f'제자리 회전 {math.degrees(e):+.0f}도 -> 칸 밖'

        # ---- 칸에서 빠져나오기 ----
        if sub == 'CLEAR':
            if enc < M3_ENC_RATIO - 0.15 or pe > M3_CLEAR_MAX:
                p['sub'], p['t_sub'] = 'EXIT', t
                self.log(f'[도킹] 칸 밖으로 나옴 (벽 {enc * 100:.0f}%) -> m3e로')
                return 0.0, 0.0, '칸 탈출'
            return M3_CREEP_SPD, 0.0, f'칸에서 빠져나가는 중 (벽 {enc * 100:.0f}%, {pe:.1f}/{M3_CLEAR_MAX:.0f}초)'

        # ---- 종료점으로 ----
        return self._go_end(t, e_pt, NAV_SPEED)

    def _task_orbit(self, t, s_pt, e_pt):
        p = self.pt
        if self.orbit_at is not None and p.get('sub') is None:        # 부표 좌표를 직접 지정받음 -> 색 탐지 생략
            cw = ROTATE_CW.get(self.orbit_color, True)
            p.update(sub='ORBIT', center=self.orbit_at, cw=cw, accum=0.0, prev=None, r=ORBIT_R_COORD)
            self.log(f'[탐색] 지정 좌표 {self.orbit_at[0]:.7f}, {self.orbit_at[1]:.7f} -> {"시계" if cw else "반시계"} 선회 (색 인식 생략)')
        p.setdefault('sub', 'SEARCH')
        p.setdefault('streak', 0)
        p.setdefault('samples', [])
        if p['sub'] == 'SEARCH' and t - p.setdefault('t_search', t) > ORBIT_SEARCH_SEC:
            p['sub'] = 'EXIT'
            self.log(f'[탐색] {ORBIT_SEARCH_SEC:.0f}초 동안 {self.orbit_color} 부표를 못 찾음 -> 포기하고 m4e로')
            return 0.0, 0.0, '탐색 포기'
        if p['sub'] == 'SEARCH':
            p.setdefault('adv_brg', self.psi)                      # 들어온 방향 (도착 순간 뱃머리)
            if ORBIT_BRAKE and not p.get('braked'):
                br = self._brake()
                if br:
                    return br
                p['braked'] = True
            hits = [h for h in self._fresh_dets(t, self.orbit_color) if h.get('distance')]
            hits = [h for h in hits if all(
                haversine(*project(self.lat, self.lon, wrap(self.psi - h['angle']), h['distance']), *v) > STRUCT_EXCLUDE_R
                for v in self.visited_structures)]
            if hits:
                h = min(hits, key=lambda x: x['distance'])
                p['streak'] = sum(p.setdefault('win', [])[-9:]) + 1
                p['win'] = (p['win'] + [1])[-10:]
                p['samples'].append(project(self.lat, self.lon, wrap(self.psi - h['angle']), h['distance']))
                p['samples'] = p['samples'][-ORBIT_SAMPLES:]
                if p['streak'] >= ORBIT_CONFIRM and len(p['samples']) >= min(ORBIT_SAMPLES, ORBIT_CONFIRM):
                    lat = sum(s[0] for s in p['samples']) / len(p['samples'])
                    lon = sum(s[1] for s in p['samples']) / len(p['samples'])
                    cw = ROTATE_CW.get(self.orbit_color, True)
                    p.update(sub='ORBIT', center=(lat, lon), cw=cw, accum=0.0, prev=None)
                    self.log(f'[탐색] {self.orbit_color} 부표 좌표 추정 {lat:.7f}, {lon:.7f} -> '
                             f'{"시계" if cw else "반시계"} 선회 시작')
                    return 0.0, 0.0, '부표 확정'
                turn = max(-MAX_TURN, min(MAX_TURN, 1.0 * h['angle']))
                return 0.15, turn, f'부표 확인 중 {p["streak"]}/{ORBIT_CONFIRM} ({h["distance"]:.1f} m)'
            p['win'] = (p.setdefault('win', []) + [0])[-10:]
            p['streak'] = sum(p['win'])
            el = t - p['t_search']
            if el < ORBIT_LOOK_SEC:                                   # ① 제자리에서 둘러보기
                return 0.0, SEARCH_TURN, f'{self.orbit_color} 부표 둘러보기 ({el:.0f}/{ORBIT_LOOK_SEC:.0f}초)'
            if not p.get('adv_done'):                                 # ② 들어온 방향으로 앞으로 나가며 찾기
                st = p.setdefault('adv_start', (self.lat, self.lon))
                dd = haversine(*st, self.lat, self.lon)
                if dd < ORBIT_ADV_MAX:
                    if not p.get('adv_log'):
                        p['adv_log'] = True
                        self.log(f'[탐색] 둘러봐도 {self.orbit_color} 안 보임 -> 앞으로 {ORBIT_ADV_MAX:.0f} m 나가며 찾기')
                    fwd, turn = self._steer_to(p['adv_brg'], ORBIT_ADV_SPEED)
                    av = self._avoid(p['adv_brg'], 1.2)
                    return (*(av or (fwd, turn)), f'{self.orbit_color} 부표 찾으며 전진 {dd:.1f}/{ORBIT_ADV_MAX:.0f} m' + (' (회피)' if av else ''))
                p['adv_done'] = True
                self.log(f'[탐색] {ORBIT_ADV_MAX:.0f} m 나가도 못 찾음 -> 다시 둘러보기')
            return 0.0, SEARCH_TURN, f'{self.orbit_color} 부표 다시 둘러보기'          # ③
        if p['sub'] == 'ORBIT':
            d, beta = self._dist_brg(p['center'])
            R_ = p.get('r', ORBIT_R)
            fwd, turn, e = orbit_cmd(d, beta, self.psi, R_, p['cw'],
                                     ORBIT_APPROACH_SPEED if d > R_ + ORBIT_RING_TOL else ORBIT_SPEED,
                                     ORBIT_KP, ORBIT_KR, MAX_TURN)
            close = [(a, r) for a, r in self._front_points(max_r=ORBIT_MIN_CLEAR, half_deg=100)]
            if close:                                  # 부표에 너무 붙으면 바깥쪽으로
                a, _ = min(close, key=lambda x: x[1])
                turn = -0.6 if a > 0 else 0.6
            if p['prev'] is not None and abs(d - p.get('r', ORBIT_R)) < ORBIT_RING_TOL:
                p['accum'] += wrap(self.psi - p['prev'])
            p['prev'] = self.psi
            prog = p['accum'] if p['cw'] else -p['accum']
            if prog >= 2 * math.pi * ORBIT_LAPS:
                p['sub'] = 'EXIT'
                self.log(f'[탐색] 선회 완료 {math.degrees(prog):.0f}° -> 종료점으로')
                return 0.0, 0.0, '선회 완료'
            return fwd, turn, f'선회 {math.degrees(prog):.0f}°/{360 * ORBIT_LAPS:.0f}° (거리 {d:.1f} m)'
        return self._go_end(t, e_pt, NAV_SPEED)


# ======================= ROS 노드 =======================
def preflight(T, docks, cfg, order, corridor, hold_sec, orbit_r, hd_off_deg, log):
    """출발 전 설정 점검: 빠진 좌표·위험한 설정을 경고로 보여줌."""
    warn = []
    log('========== 출발 전 점검 ==========')
    for task in order:
        s_k, e_k = TASK_KEYS[task]
        ok = T.get(s_k) is not None and T.get(e_k) is not None
        val = f'{T[s_k][0]:.6f}, {T[s_k][1]:.6f}' if ok else ''
        log(f'  {TASK_NAME_KR[task]:<8} {s_k}/{e_k}: {"OK  " + s_k + " = " + val if ok else "좌표 없음 -> 건너뜀"}')
    if 'hold' in order and T.get('m2s') is not None:
        if HOLD_MODE == 'zone' and T.get('m2c') is None:
            warn.append('위치유지 구역 중심 m2c 없음 -> 부표 근처 방식(buoy)으로 동작')
    if 'dock' in order and T.get('m3s') is not None:
        n = sum(1 for v in docks.values() if v is not None)
        log(f'  도크 칸 좌표: {n}/3개')
        if n < 3:
            warn.append('도크 칸 좌표가 3개 다 없음 -> 다른 미션 부표를 도크로 착각할 수 있음, 카메라만으로 접근')
    dc = cfg.get('mission_3', {})
    oc = cfg.get('mission_4', {})
    log(f'  도킹 목표: {dc.get("color")} {dc.get("shape")} (판단: {"색만" if DOCK_MATCH == "color" else "색+모양"})')
    log(f'  탐색 목표: {oc.get("color")} ({"시계" if ROTATE_CW.get(oc.get("color"), True) else "반시계"}), 선회 반경 {orbit_r} m')
    if oc.get('color') == 'K':
        warn.append('탐색 목표가 검정(K) -> camera_node가 검정을 인식하는지 꼭 확인')
    log(f'  위치유지 {hold_sec:.0f}초 / 장애물 통로 반폭 {corridor} m / 헤딩 보정 {hd_off_deg:+.0f}°')
    if abs(hd_off_deg) > 0.1:
        warn.append(f'헤딩 보정 {hd_off_deg:+.0f}° 적용 중 (장비 정렬이 맞으면 0이어야 함)')
    for w_ in warn:
        log('  [경고] ' + w_)
    log('==================================')
    return warn


def main():
    import os
    import datetime
    import rclpy
    from rclpy.node import Node
    from geometry_msgs.msg import Twist
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import String
    from smc_3000_msgs.msg import DrpvaA, ImuattA
    global HOLD_SEC, AVOID_CORRIDOR_HALF, ORBIT_R

    # 좌표 파일을 경로로 직접 읽음 (워크스페이스가 여러 개라 import 하면 엉뚱한 파일을 읽을 수 있음. 빌드도 필요 없음)
    cfg_path = os.path.expanduser(os.environ.get('KABOAT_FIELD_CONFIG', FIELD_CONFIG_PATH))
    try:
        ns = {}
        exec(open(cfg_path, encoding='utf-8').read(), ns)
        MISSION_TARGETS = ns['MISSION_TARGETS']
        DOCK_SECTORS = ns.get('DOCK_SECTORS', FALLBACK_DOCK)
        MISSION_TARGETS_CONFIG = ns.get('MISSION_TARGETS_CONFIG', FALLBACK_CFG)
        ns_tables = {'DOCK_COLOR_TO_SECTOR': ns.get('DOCK_COLOR_TO_SECTOR', {}), 'ORBIT_COLOR_TO_POS': ns.get('ORBIT_COLOR_TO_POS', {})}
        src = cfg_path
    except Exception as ex:
        try:
            import kaboat_navigation.field_config as _fc
            MISSION_TARGETS, DOCK_SECTORS, MISSION_TARGETS_CONFIG = _fc.MISSION_TARGETS, _fc.DOCK_SECTORS, _fc.MISSION_TARGETS_CONFIG
            ns_tables = {'DOCK_COLOR_TO_SECTOR': getattr(_fc, 'DOCK_COLOR_TO_SECTOR', {}), 'ORBIT_COLOR_TO_POS': getattr(_fc, 'ORBIT_COLOR_TO_POS', {})}
            src = f'{_fc.__file__} (경로 파일 읽기 실패: {ex})'
        except Exception:
            MISSION_TARGETS, DOCK_SECTORS, MISSION_TARGETS_CONFIG = FALLBACK_TARGETS, FALLBACK_DOCK, FALLBACK_CFG
            ns_tables = {}
            src = '파일 내 FALLBACK (좌표 없음)'

    class AllInOne(Node):
        def __init__(self):
            super().__init__('kaboat_all_in_one')
            p = self.declare_parameter

            def pn(name, default):
                """숫자 파라미터: -p x:=0 과 -p x:=0.0 둘 다 받는다 (ROS2 기본값 타입 고정 회피)."""
                from rclpy.parameter import Parameter
                from rcl_interfaces.msg import ParameterDescriptor
                try:
                    v = self.declare_parameter(name, None,
                                               ParameterDescriptor(dynamic_typing=True)).value
                except Exception:
                    v = None
                if v is None or isinstance(v, bool):
                    return float(default)
                try:
                    return float(v)
                except (TypeError, ValueError):
                    return float(default)

            only = p('only', '').value
            start_from = p('start_from', '').value
            self.scan_offset = math.radians(p('scan_offset_deg', 180.0).value)   # 라이다가 거꾸로 달림: 라이다 180° = 배 정면
            self.scan_invert = p('scan_invert', False).value
            self.scan_min = p('scan_min_range', 0.45).value   # 이보다 가까운 점(하우징 기둥)은 무시
            hd_off_deg = p('heading_offset_deg', 0.0).value   # 장비에서 INS ANGLE 0 0 180 설정 완료 -> 기본 0
            self.hd_off = math.radians(hd_off_deg)
            self.hd_src = p('heading_source', 'auto').value   # ins = INS 그대로 / cog = 진행방향 / auto = INS + 진행방향으로 학습한 보정
            self.trim = p('turn_trim', 0.0).value             # 직진 중 한쪽으로 휘면 반대 부호로 (예: 오른쪽으로 휨 -> +0.03)
            self.bias, self.bias_n, self.t_bias_log = 0.0, 0, 0.0
            self.prev_ins, self.t_prev_ins = None, 0.0
            self.cmd_fwd, self.turn_f = 0.0, 0.0
            # 당일 발표된 목표를 field_config 빌드 없이 바로 바꾸기 ('' 이면 field_config 값 사용)
            cfg = {k: dict(v) for k, v in MISSION_TARGETS_CONFIG.items()}
            dc, ds, oc = p('dock_color', '').value, p('dock_shape', '').value, p('orbit_color', '').value
            if dc:
                cfg.setdefault('mission_3', {})['color'] = dc
            if ds:
                cfg.setdefault('mission_3', {})['shape'] = ds
            if oc:
                cfg.setdefault('mission_4', {})['color'] = oc
            # 규정 값 (0 이하면 코드 기본값 유지)
            global HOLD_SEC, AVOID_CORRIDOR_HALF, ORBIT_R, PRE_FORWARD_M, AVOID_LIDAR_ONLY, ENTRY_USE_CAM
            global ORBIT_R_COORD, NO_ENTRY, DOCK_NO_AVOID, DOCK_STOP_DIST, DOCK_EXTRA_MAX, VFH_SAFE, M3_DEEP_SPD
            global M5_MODE, M5_HALF, M5_SPEED, M5_ASTAR, M5_MEM_SEC, M5_EDGE_IN, M5_OUT_SLACK, M5_BACK_SEC_P, M5_TURN_K, TASK_TIMEOUT, M3_MODE, M3_FIRST_SIDE, M3_LSHAPE, M3_DEEP_SEC
            global GATE_ONE_W, GATE_SPEED, GATE_PASS_SKIP, GATE_CORR_HALF, GATE_W
            global M3_ENC_RATIO, M3_ENC_R, M3_USE_SLOT, M3_GUARD_FRONT, M3_WALL_MIN
            v = p('hold_sec', 0.0).value
            HOLD_SEC = v if v > 0 else HOLD_SEC
            v = p('corridor', 0.0).value
            AVOID_CORRIDOR_HALF = v if v > 0 else AVOID_CORRIDOR_HALF
            v = pn('orbit_r', 0.0)
            if v > 0:
                ORBIT_R = ORBIT_R_COORD = v           # 색으로 찾든 좌표로 돌든 같은 반경
            NO_ENTRY = bool(p('no_entry', NO_ENTRY).value)                 # false 면 미션5에서 흰 부표 입구를 찾음
            DOCK_NO_AVOID = not bool(p('dock_avoid', not DOCK_NO_AVOID).value)
            v = pn('dock_stop', 0.0)
            DOCK_STOP_DIST = v if v > 0 else DOCK_STOP_DIST
            v = pn('dock_extra', 0.0)
            DOCK_EXTRA_MAX = v if v > 0 else DOCK_EXTRA_MAX
            v = pn('vfh_safe', 0.0)
            VFH_SAFE = v if v > 0 else VFH_SAFE       # (구 방식) 미션5 경로-장애물 최소 간격
            # ---- 미션1 항로추종 ----
            GATE_ONE_W = pn('gate_one_w', GATE_ONE_W)            # 한쪽만 보일 때 게이트 방향 비중 (0 = 직선)
            v = pn('gate_speed', 0.0)
            GATE_SPEED = v if v > 0 else GATE_SPEED
            GATE_PASS_SKIP = pn('gate_pass_skip', GATE_PASS_SKIP)  # 부표 이 거리 안이면 색 가드 생략 (0=끔)
            v = pn('gate_corridor', 0.0)
            GATE_CORR_HALF = v if v > 0 else GATE_CORR_HALF            # 미션1 좌표 통로 반폭 (기본 꺼짐)
            v = pn('gate_w', 0.0)
            GATE_W = v if v > 0 else GATE_W                            # 짝이 보일 때 게이트 중앙 비중
            # ---- 미션5 단순 전진형 ----
            M5_MODE = str(p('m5_mode', M5_MODE).value)            # simple / old
            v = pn('m5_half', 0.0)
            M5_HALF = v if v > 0 else M5_HALF                     # 통로 반폭(m). 노란 줄 폭 절반보다 조금 작게
            v = pn('m5_speed', 0.0)
            M5_SPEED = v if v > 0 else M5_SPEED
            v = pn('m5_edge_in', 0.0)
            M5_EDGE_IN = v if v > 0 else M5_EDGE_IN               # 경계 여유선. 작을수록 경계 앞 확꺾임이 줄고 줄에 더 붙음
            M5_OUT_SLACK = pn('m5_out_slack', M5_OUT_SLACK)  # 경계 바깥 여유 (복귀 모드 진입을 늦춤)
            M5_BACK_SEC_P = pn('m5_back_sec', M5_BACK_SEC_P) # 끼임 후진 시간. 0 = 후진 없음
            v = pn('m5_turn_k', 0.0)
            M5_TURN_K = v if v > 0 else M5_TURN_K                 # 경로 각 -> 회전. 작을수록 부드럽고 반응 느림
            TASK_TIMEOUT = dict(TASK_TIMEOUT, avoid=pn('m5_max_sec', TASK_TIMEOUT['avoid']))
            M5_ASTAR = bool(p('m5_astar', M5_ASTAR).value)        # A* 길잡이 켜기/끄기
            M5_MEM_SEC = pn('m5_mem_sec', M5_MEM_SEC)  # 라이다 점 기억 초 (0=끔)
            # ---- 미션3 색 기반 ㄴ자 도킹 ----
            M3_MODE = str(p('m3_mode', M3_MODE).value)            # color / old
            M3_FIRST_SIDE = str(p('m3_first_side', M3_FIRST_SIDE).value)
            M3_LSHAPE = bool(p('m3_lshape', M3_LSHAPE).value)
            M3_USE_SLOT = bool(p('m3_use_slot', M3_USE_SLOT).value)
            v = pn('m3_deep_sec', 0.0)
            M3_DEEP_SEC = v if v > 0 else M3_DEEP_SEC             # 선미 넣는 시간 (길면 더 깊이)
            v = pn('m3_deep_spd', 0.0)
            M3_DEEP_SPD = v if v > 0 else M3_DEEP_SPD            # 선미 넣을 때 출력. 낮을수록 살살 들어감
            v = pn('m3_enc_ratio', 0.0)
            M3_ENC_RATIO = v if v > 0 else M3_ENC_RATIO
            v = pn('m3_enc_r', 0.0)
            M3_ENC_R = v if v > 0 else M3_ENC_R
            v = pn('m3_guard_front', 0.0)
            M3_GUARD_FRONT = v if v > 0 else M3_GUARD_FRONT
            v = pn('m3_wall_min', 0.0)
            M3_WALL_MIN = v if v > 0 else M3_WALL_MIN
            PRE_FORWARD_M = pn('pre_forward', PRE_FORWARD_M)   # 미션 시작 전 직진 거리(m). 도크 출발이면 2.0
            AVOID_LIDAR_ONLY = bool(p('avoid_lidar_only', AVOID_LIDAR_ONLY).value)   # False 면 미션5 회피에 카메라도 다시 사용
            ENTRY_USE_CAM = bool(p('entry_use_cam', ENTRY_USE_CAM).value)            # False 면 입구 찾기도 라이다만

            order = list(TASK_ORDER)
            if only:
                order = [only]
            elif start_from in order:
                order = order[order.index(start_from):]

            # 기록 파일 (SSH가 끊겨도 남음)
            stamp = datetime.datetime.now().strftime('%m%d_%H%M%S')
            self.csv = open(os.path.expanduser(f'~/allinone_log_{stamp}.csv'), 'w')
            self.csv.write('time,t,task,phase,sub,lat,lon,heading_deg,speed,fwd,turn,cam_obstacles,gps_ok,info\n')
            self.evf = open(os.path.expanduser(f'~/allinone_events_{stamp}.txt'), 'w')

            def log(msg):
                self.get_logger().info(msg)
                self.evf.write(f"{datetime.datetime.now().strftime('%H:%M:%S')} {msg}\n")
                self.evf.flush()
            self.log = log
            log(f'좌표 출처: {src} / 실행 순서: {[TASK_NAME_KR[o] for o in order]}')
            log(f'기록 파일: {self.csv.name} / 이벤트: {self.evf.name}')
            preflight(MISSION_TARGETS, DOCK_SECTORS, cfg, order, AVOID_CORRIDOR_HALF, HOLD_SEC, ORBIT_R, hd_off_deg, log)
            log(f'출발 전진: {PRE_FORWARD_M:.1f} m' if PRE_FORWARD_M > 0 else '출발 전진: 안 함')
            log(('회피 판단: 라이다만' if AVOID_LIDAR_ONLY else '회피 판단: 라이다 + 카메라(미션5)') +
                f" / 미션5 입구 찾기: {'안 함 (m5s -> m5e 직행)' if NO_ENTRY else ('라이다 + 카메라' if ENTRY_USE_CAM else '라이다만')}")
            log(f'미션1: 출력 {GATE_SPEED:.2f} / 짝 보이면 게이트 중앙 비중 {GATE_W:.2f}, '
                f'한쪽만 보이면 {"m1s-m1e 직선 그대로" if GATE_ONE_W <= 0 else f"비중 {GATE_ONE_W:.2f}"} / '
                f'통로 제한 {"꺼짐" if GATE_CORR_HALF > 50 else f"반폭 {GATE_CORR_HALF:.1f} m"} / '
                f'통과중 가드 생략 {"끔" if GATE_PASS_SKIP <= 0 else f"{GATE_PASS_SKIP:.1f} m"}')
            if M5_MODE == 'old':
                log(f'미션5: 구 방식(입구찾기+VFH). 통과 가능 부표 간격 {(VFH_SAFE + 0.05) * 2:.2f} m 이상')
            else:
                log(f'미션5: 단순 전진형. 통로 반폭 {M5_HALF:.1f} m '
                    f'(여유선 {M5_HALF - M5_EDGE_IN:.1f} m 부터 후보 제한, '
                    f'{M5_HALF + M5_OUT_SLACK:.1f} m 넘으면 복귀 모드) / 출력 {M5_SPEED:.2f} / '
                    f'정지 없음 / 후진은 {M5_STUCK_SEC:.0f}초간 {M5_STUCK_M:.1f} m 못 갈 때만 '
                    f'({"후진 끔" if M5_BACK_SEC_P <= 0 else f"후진 {M5_BACK_SEC_P:.0f}초, 같은 자리 {M5_BACK_MAX}회 넘으면 생략"}) / '
                    f'통과 가능 부표 간격 {(M5_SAFE + 0.05) * 2:.2f} m 이상 / 회전 이득 {M5_TURN_K:.1f} '
                    f'(최대회전 {math.degrees(MAX_TURN / M5_TURN_K):.0f}도부터 포화)')
                _lim = TASK_TIMEOUT.get('avoid') or 0
                log('미션5 시간제한: ' + ('없음 (마지막 미션)' if _lim <= 0 else f'{_lim:.0f}초')
                    + ' / 멈춤감지·회피 후진 금지')
                log(f'미션5 길잡이: A* {"켬" if M5_ASTAR else "끔"} (격자 {M5_ASTAR_CELL:.2f} m, '
                    f'막힘 {M5_ASTAR_BLOCK:.2f} m, {M5_ASTAR_LOOK:.1f} m 앞 조준) / '
                    f'라이다 기억 {M5_MEM_SEC:.1f}초{" (끔)" if M5_MEM_SEC <= 0 else ""}')
            if M3_MODE == 'old':
                log('미션3: 구 방식(좌표+섹터 판정)')
            else:
                log(f'미션3: 색 기반 {"ㄴ자" if M3_LSHAPE else "직접 추종"} / 먼저 볼 쪽 '
                    f'{"오른쪽" if str(M3_FIRST_SIDE).lower().startswith("r") else "왼쪽"} / '
                    f'칸 틈 조준 {"사용" if M3_USE_SLOT else "안 함"} / '
                    f'갇힘 ±90도 {M3_ENC_RATIO * 100:.0f}%가 {M3_ENC_R:.1f} m 안 -> '
                    f'{M3_DEEP_SEC:.1f}초 더 전진(출력 {M3_DEEP_SPD:.2f}) / '
                    f'보험 정면통로 {M3_GUARD_FRONT:.1f} m / 몸통 무시 {M3_WALL_MIN:.2f} m')
            log(f'도킹: 회피 {"안 함" if DOCK_NO_AVOID else "함"} / 앞벽 {DOCK_STOP_DIST:.2f} m 에서 정지 / 칸 좌표 지나 최대 {DOCK_EXTRA_MAX:.1f} m'
                f' | 선회 반경 {ORBIT_R:.1f} m (좌표 지정 시 {ORBIT_R_COORD:.1f} m)')

            self.brain = Brain(MISSION_TARGETS, DOCK_SECTORS, cfg, order, log=log)
            # ---- 색만 넣으면 색->칸 / 색->좌표 자동 연결 (명시 지정이 우선) ----
            dcs = ns_tables.get('DOCK_COLOR_TO_SECTOR', {})
            ocp = ns_tables.get('ORBIT_COLOR_TO_POS', {})
            dk = p('dock_at', '').value
            dc = cfg.get('mission_3', {}).get('color', '')
            if not dk and dc in dcs:
                dk = dcs[dc]
                log(f'[자동] 도킹 색 {dc} -> {dk} 칸 (카메라 판단 생략)')
            self.brain.dock_at = dk
            oa = p('orbit_at', '').value
            oc = cfg.get('mission_4', {}).get('color', '')
            if oa:
                try:
                    la, lo = [float(x) for x in oa.split(',')]; self.brain.orbit_at = (la, lo)
                except Exception:
                    log(f'[경고] orbit_at 값을 못 읽음: {oa}')
            elif oc in ocp and ocp[oc]:
                self.brain.orbit_at = tuple(ocp[oc])
                log(f'[자동] 탐색 색 {oc} -> 좌표 {self.brain.orbit_at} (색 인식 생략)')
            if dk:
                log(f'[설정] 도킹 칸: {dk}')
            if self.brain.orbit_at:
                log(f'[설정] 탐색 부표 좌표: {self.brain.orbit_at}')
            self.hd_imu = None
            self.t_imu = 0.0
            self.t0 = time.time()
            self.gps_ok = False
            self.t_gps_lost = None
            self.pub = self.create_publisher(Twist, '/cmd_final', 10)
            self.state_pub = self.create_publisher(String, 'mission/active', 10)
            self.create_subscription(DrpvaA, '/smc3000/drpva', self.drpva_cb, 10)
            self.create_subscription(ImuattA, '/smc3000/imuatta', self.imu_cb, 10)
            self.create_subscription(LaserScan, '/scan', self.scan_cb, 10)
            self.create_subscription(String, 'camera/detections', self.det_cb, 10)
            self.create_subscription(String, 'depth/buoys', self.depth_cb, 10)
            self.create_timer(0.1, self.loop)
            self.t_log = 0.0
            self.t_flush = 0.0

        def imu_cb(self, m):
            if 'SOL_COMPUTED' in m.sol_status:
                self.hd_imu, self.t_imu = wrap(math.radians(m.heading) + self.hd_off), time.time()

        def drpva_cb(self, m):
            self.brain.t_raw = time.time()                         # 정렬 전이라도 데이터가 오고 있음
            if 'SOL_COMPUTED' not in m.sol_status or (m.lat == 0.0 and m.lon == 0.0):
                return
            now = time.time()
            ins = self.hd_imu if (self.hd_imu is not None and now - self.t_imu < 0.5) else wrap(math.radians(m.heading) + self.hd_off)
            spd = math.hypot(m.ve, m.vn)
            cog = math.atan2(m.ve, m.vn) if spd > 0.6 else None        # 실제 진행방향 (북 0, 시계방향)
            rate = abs(wrap(ins - self.prev_ins)) / max(now - self.t_prev_ins, 1e-3) if self.prev_ins is not None else 9.0
            self.prev_ins, self.t_prev_ins = ins, now
            # 앞으로 곧게 가는 중이면 (전진 명령, 회전 느림) INS와 진행방향의 차이를 천천히 학습
            fwd_ok = getattr(self, 't_fwd0', None) is not None and now - self.t_fwd0 > 3.0   # 전진 명령이 3초 이상 이어졌을 때만
            d_chk = wrap(cog - ins - self.bias) if cog is not None else 0.0
            sane = self.bias_n < 20 or abs(d_chk) < math.radians(35)                          # 이미 배운 값과 35° 넘게 다르면 버림(후진·미끄러짐)
            if cog is not None and spd > 0.8 and fwd_ok and sane and rate < math.radians(8):
                d = wrap(cog - ins)
                self.bias = d if self.bias_n == 0 else wrap(self.bias + 0.05 * wrap(d - self.bias))
                self.bias_n += 1
                if now - self.t_bias_log > 10.0:
                    self.t_bias_log = now
                    self.log(f'[헤딩] 진행방향 기준 보정 {math.degrees(self.bias):+.0f}° (학습 {self.bias_n}회)')
            if self.hd_src == 'ins':
                psi = ins
            elif self.hd_src == 'cog':
                psi = cog if cog is not None else wrap(ins + self.bias)
            else:
                psi = wrap(ins + self.bias) if self.bias_n >= 20 else (cog if cog is not None else ins)
            if not getattr(self, 'checked', False):
                self.checked = True
                firsts = [v for v in (self.brain.T.get(TASK_KEYS[t_][0]) for t_ in self.brain.order) if v is not None]
                if firsts:
                    d0 = haversine(m.lat, m.lon, *firsts[0])
                    self.log(f'[점검] 지금 위치 {m.lat:.6f}, {m.lon:.6f} / 첫 시작점까지 {d0:.0f} m')
                    if d0 > 500:
                        self.log('[경고] 시작점이 500 m 넘게 떨어져 있음 -> 좌표 파일이 다른 장소 것일 수 있음! 위 "좌표 출처" 확인')
            self.brain.set_gps(now, m.lat, m.lon, wrap(psi), spd)

        def scan_cb(self, m):
            angles, ranges = [], []
            for i, r in enumerate(m.ranges):
                a = m.angle_min + i * m.angle_increment + self.scan_offset
                a = -a if self.scan_invert else a
                angles.append(wrap(a))
                ranges.append(r if (math.isfinite(r) and r >= self.scan_min) else 0.0)
            self.brain.set_scan(time.time(), angles, ranges)

        def det_cb(self, m):
            try:
                self.brain.set_dets(time.time(), json.loads(m.data))
            except Exception:
                pass

        def depth_cb(self, m):
            try:
                self.brain.set_depth_buoys(time.time(), json.loads(m.data))
            except Exception:
                pass

        def loop(self):
            now = time.time()
            b = self.brain
            gps_ok = b.lat is not None and now - b.t_gps <= GPS_TIMEOUT
            if gps_ok != self.gps_ok:                  # GPS 끊김/복구 기록
                if not gps_ok and b.lat is not None:
                    self.t_gps_lost = now
                    self.log('[GPS] 위치가 끊김 -> 정지하고 대기')
                elif gps_ok and self.t_gps_lost:
                    self.log(f'[GPS] 위치 복구 ({now - self.t_gps_lost:.0f}초 끊겼었음) -> 이어서 진행')
                self.gps_ok = gps_ok
            try:
                fwd, turn, info = b.step(now)
            except Exception as ex:                    # 판단 코드 오류 시 정지
                fwd, turn, info = 0.0, 0.0, f'오류 -> 정지: {ex}'
                self.log(info)
            if fwd > 0.2 and abs(turn) < 0.15:            # 직진 중에만 좌우 힘 차이 보정
                turn += self.trim
            turn = max(self.turn_f - TURN_RATE, min(self.turn_f + TURN_RATE, turn))   # 회전 급변 방지
            self.turn_f, self.cmd_fwd = turn, fwd
            if fwd > 0.2:
                if getattr(self, 't_fwd0', None) is None:
                    self.t_fwd0 = now
            else:
                self.t_fwd0 = None
            cmd = Twist()
            cmd.linear.x, cmd.angular.z = float(fwd), float(turn)
            self.pub.publish(cmd)
            st = String()
            st.data = b.task
            self.state_pub.publish(st)
            sub = '' if b.finished else str(b.pt.get('sub', ''))
            phase = '' if b.finished else b.phase
            hd = math.degrees(b.psi) % 360 if b.psi is not None else float('nan')
            self.csv.write(f"{datetime_now()},{now - self.t0:.2f},{b.task},{phase},{sub},"
                           f"{b.lat if b.lat else 0:.8f},{b.lon if b.lon else 0:.8f},{hd:.1f},{getattr(b, 'spd', 0.0):.2f},"
                           f"{fwd:.2f},{turn:.2f},{len(b.cam_mem)},{int(gps_ok)},\"{str(info).replace(chr(34), chr(39))}\"\n")
            if now - self.t_flush > 1.0:
                self.t_flush = now
                self.csv.flush()
            if now - self.t_log > 1.0:
                self.t_log = now
                self.get_logger().info(f'[{TASK_NAME_KR.get(b.task, b.task)} {phase}/{sub}] {info} | 명령 {fwd:+.2f}, {turn:+.2f}')

    def datetime_now():
        import datetime as _d
        return _d.datetime.now().strftime('%H:%M:%S.%f')[:-4]

    rclpy.init()
    node = AllInOne()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            for _ in range(3):
                node.pub.publish(Twist())
            node.log('종료')
            node.csv.close()
            node.evf.close()
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
