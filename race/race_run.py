#!/usr/bin/env python3
"""
2026 대학생 자율운항선박 경진대회 (VIVID BUSAN, 부산 북항) - 레이스 주행 노드

구조: kaboat_all_in_one.py 를 그대로 읽어서 쓰고, '주행 로직'만 바꾼다.
  - 회피 엔진 = 올인원 미션5 단순 전진형(_task_avoid_simple) 그대로. 여기서는 안 건드림 (팀이 시뮬로 따로 검증).
  - 이 파일이 하는 일 = 출발 대기 / 구간(웨이포인트) 진행 / 직선 가속 / 코너 감속 / 회전 여유 확보 / GPS 끊김 버티기.

채점 (대회 개요 1119판): 중간위치 +50, 최종위치 +200, 5분 제한, 충돌 -20/회,
  10초 이상 접촉 시 실격(중간위치 도달 전), 30초 단위 잔여시간 보너스, 토너먼트 선착순 보너스, 부정출발 2회 패배.

좌표: field_config.py 에 아래 한 줄만 추가 (출발점은 안 적음 - 출발 신호 순간의 배 위치가 첫 구간 시작점)
    RACE_WAYPOINTS = [(중간1 위도, 경도), (중간2 ...), (최종 위도, 경도)]
  또는 실행 때 바로:  --wp "35.1,129.0;35.2,129.1"

실행 (장비 노드 + thruster_output 은 따로 켠다. 올인원은 켜지 말 것 - /cmd_final 충돌):
    python3 race_run.py                       # 엔터 치면 출발
    python3 race_run.py --half 3.0 --ros-args -p scan_min_range:=0.45   # 가속 켜려면 --speed 0.85 (비추천)
  출발: 터미널에서 엔터. 그 전에는 출력 0 (부정출발 방지).
"""
import argparse
import contextlib
import datetime
import json
import math
import os
import sys
import threading

ALLINONE_PATH = os.environ.get('RACE_ALLINONE', '~/kaboat_all_in_one.py')

# ======================= 레이스 주행 설정 (회피 엔진 상수는 올인원 쪽) =======================
RACE_SPEED = 0.70          # 앞이 멀리 뚫린 직선에서 올릴 출력 (올인원 M5_SPEED 0.70 과 같으면 = 가속 없음). --speed 0.85 로 켬
                           # 11/28: 0.85 -> 0.70. 실제 배 운동 시뮬 80판: 0.70 = 실격 0 / 최장 접촉 5.0초, 0.85 = 최장 8.8초 / 미완 4
BOOST_CLEAR_M = 5.0        # 정면 콘 안에 이 거리까지 라이다 점이 없어야 가속
BOOST_HALF_DEG = 25.0      # 가속 판단 정면 콘 반각
BOOST_MAX_TURN = 0.20      # 회전 명령이 이보다 크면 가속 안 함 (꺾는 중엔 엔진 출력 그대로)
CORNER_SLOW_M = 3.0        # 중간점 이 거리 안에서 다음 구간이 크게 꺾이면
CORNER_SLOW_DEG = 45.0     #   (이 각도 이상) 가속 끔 -> 엔진 기본 출력으로 코너 진입
WP_R = 2.0                 # 중간점 도달 반경(m). 대회 '도달' 판정 기준을 08:30 회의에서 확인하고 맞출 것
FINAL_R = 1.5              # 최종점 도달 반경(m)
FINISH_HALF = 3.0          # 최종점 '도착선': 최종점을 지나는 진행선 수직선을 최종점 좌우 이 거리 안에서 넘으면 완주. 0 = 끔 (반경만)
FINISH_EXT = 6.0           #   도착선 모드에선 엔진에 최종점보다 이만큼 뒤 점을 줌 -> 끝 2 m 에서 점 정중앙으로 꺾어 들어가지 않고
                           #   뚫린 쪽으로 선을 넘음 (11/28 예선 2차: 오른쪽 큰 길 두고 가운데로 가다 부표에 박음)
OVERSHOOT_M = 1.0          # 점을 반경 밖으로 이만큼 지나치면 그 자리에서 점으로 다시 돌아감 (_overshot)
REAPP_DEG = 35.0           #   다시 돌아갈 때: 점 방향과 선수각 차이가 이보다 크면 먼저 저속으로 돌려 세움
REAPP_SPD = 0.20           #   그때 전진 출력 (실제 배 회전 반경: 0.70 이면 약 6 m, 0.20 이면 약 2 m)
TURN_SLOW_SPD = 0.35       # 회전 명령이 최대(MAX_TURN 의 90%)이고 실제 속도가 TURN_SLOW_V 넘으면 전진 상한. 0 = 끔
TURN_SLOW_V = 1.0          #   (m/s) 이보다 느리면 이미 반경이 작아서 안 줄임 (느린 시뮬 기본 운동에서는 안 걸림 -> 기존 시험 그대로)
                           #   실제 배(11/27 로그)는 명령 1.0 에 2.6 m/s 인데 회전은 0.5 rad/s 뿐 -> 최대로 꺾어도 반경 6~7 m.
                           #   크게 꺾을 땐 속도를 줄여야 반경이 줄어듦 (실제 배 운동 시뮬 80판 비교, 11/28)
LINE_PASS_TOL = 1.5        # 중간점을 반경 밖으로 지나쳐도, 구간 끝 수직선을 이 옆 거리 안에서 넘으면 도달로 봄 (되돌아가기 방지)
PRE_M = 2.0                # 출발 후 판단 없이 직진할 거리 (INS 정렬 + 출발 지점 벗어나기)
PRE_SPEED = 0.60           # 그때 출력 (올인원 0.35 -> 출발 반응 빠르게)
PRE_MAX_SEC = 6.0          # GPS로 거리 못 재면 이 시간까지만
GPS_COAST_SEC = 3.0        # GPS가 끊겨도 이 시간까지는 마지막 방향으로 감속 직진 (다리 밑 대비). 넘으면 정지
GPS_COAST_FWD = 0.7        # 그때 마지막 전진 명령에 곱하는 비율
TIME_LIMIT = 300.0         # 대회 제한시간 (기록용 - 넘어도 멈추지는 않음)

# ---- 접촉 탈출 가드 (주행 레이어, 2026-11-25 신규) ----
# 대회: 벽/부표 10초 이상 접촉 = 실격. 시뮬(narrow_gap)에서 엔진만으로 18.1초 연속 접촉 확인.
# 방식 = 진행 감시 + 시간 제한 복구 동작 (ROS nav2 의 progress checker + BackUp/Spin recovery 와 같은 구조).
# 실제 배에서 '접촉'은 직접 못 재므로 '전진 명령 중인데 GPS 속도가 거의 0' 을 걸림으로 본다.
# 선수 라이다는 붙은 부표를 scan_min_range(0.45) 때문에 못 보므로 라이다로 판정하지 않음.
CONTACT_GUARD = True       # 끄기: --no-guard
CG_ARM_SEC = 3.0           # 출발 후 이 시간은 감시 안 함 (가속 중 저속 오판 방지)
CG_CMD = 0.15              # 전진 명령이 이 이상인데 (0.25 -> 0.15: 조심 모드 저속 0.22 도 감시되게, 11/26)
CG_YAW_DPS = 8.0           # 선수각 변화가 이보다 느리면 '안 돌고 있음' (도/초). 실제 INS 정지 시 노이즈 확인 필요
CG_SPD = 0.15              # GPS 속도가 이보다 느린 상태가 (m/s) - 현장 정지 상태 GPS 속도 노이즈 확인 필요
CG_DETECT_SEC = 1.5        # 이 시간 이어지면 '걸림'
CG_BACK_SEC = 1.2          # 복구 1: 후진 시간 (고정 - 과거 무한 후진 버그 재발 방지)
CG_BACK_M = 0.0            #   >0 이면 이 거리 물러나면 끝 (최대 CG_BACK_SEC). 0 = 시간 고정.
                           #   2026-11-26 시뮬 56판 비교: 시간 고정 1.2초 = 실격 0 / 최장 3.2초, 거리 0.5 m(최대 2초) = 최장 9.1초 -> 시간 고정 채택
CG_BACK_SPD = -0.45
CG_REAR_CLEAR = 0.6        # 뒤쪽(±25도) 이 거리 안에 물체 있으면 후진 생략 (1.0/±40도는 틈에 끼었을 때 옆 부표를 '뒤'로 오판, 시뮬 126.9초 접촉)
CG_SPIN_SEC = 1.5          # 복구 2: 열린 쪽으로 제자리 회전 (정면 1.5 m 비면 바로 끝)
CG_SPIN_TURN = 0.5
LIDAR_FWD = 0.0            # 라이다가 GPS(배 중심)보다 앞에 달린 거리(m). 엔진은 라이다 점을 '배 중심 기준'으로 계산하므로
                           # 이 값만큼 옮겨서 넘긴다. 0 = 보정 안 함 (기본). 켤 땐 실제 GPS 안테나~라이다 앞뒤 거리를 재서 넣을 것
                           # 2026-11-26 저녁 시뮬 62판 (가드+전술, 회전 금지 수정 후): 끔 = 접촉 3회/최장 4.8초/dense 60.2초,
                           # 보정+기억 = 접촉 11회/narrow_gap 미완주, 보정만 = 접촉 25회 (최악) -> 사용자 결정으로 끔. 보정만 켜는 건 금지
MEM_SEC = 0.0              # 엔진 라이다 점 기억(초) = 올인원 M5_MEM_SEC. 0 = 지금 스캔만 (기본, 위 비교 근거). --mem 2 로 켬
                           # 조심 모드 지도(15초)와는 따로 저장됨 (_cmem). 배로 판정된 물체와 그 지나간 자리는 둘 다에서 지움
CG_SAME_R = 1.5            # 이전 걸림 자리와 이 거리 안이면 '같은 자리'
#   같은 자리 1번째: 열린 쪽 / 2번째: 반대쪽 / 3번째부터: 통로 여유 큰 쪽으로 '고정'하고 옆으로 이동 (좌우 핑퐁 방지)
CG_SHIFT_M = 1.5           # 3번째부터 옆으로 옮길 거리 (번째마다 +0.7 m)
CG_SHIFT_DEG = 70.0        # 옆 이동 때 진행선 대비 각도
CG_SHIFT_SPD = 0.50
CG_SHIFT_MAX = 5.0         # 옆 이동 최대 시간

# ---- 전술 레이어 (2026-11-26 신규, 사용자 요청) ----
TACTICS = True             # 끄기: --no-tactics
# (1) 겁쟁이 모드: 엔진이 '밀고 감'(뚫린 길 없음)을 내면 밀지 않는다.
#     가장 깊이 뚫린 방향을 찾아 천천히 기어가거나 제자리에서 돌린다. 좁으면('가까이 회피') 감속.
CAUT_SPD = 0.25            # 조심 모드 전진 출력
CAUT_GO = 1.2              # 그 방향으로 이 거리 이상 뚫려 있어야 전진 (아니면 제자리 회전)
CAUT_TURN = 0.40
CAUT_SPIN_FWD = 0.15       # 조심 모드 '제자리 회전' 때 전진 출력. 시뮬(제자리 회전 40%): 0 = 실격 2 / 최장 37초, 0.15 = 실격 0 / 7.2초. 11/28 실제 로그: 전진 0 이면 최대 회전 명령에도 6.7도/초,
                           #   전진 0.15~0.3 이면 17.6도/초 (2.6배). 범퍼(정면 0.7 m)가 걸리면 전진은 0 으로 막힘
SPIN_MIN_DPS = 8.0         #   실제 회전이 이보다 느릴 때만 위 전진을 줌 (잘 도는데 전진하면 붙은 부표를 밀어 시뮬 narrow_gap 15초 접촉)
CAUT_AFTER_SEC = 0.0       # 조심 모드 끝난 뒤 이 시간 동안 전진 상한 CAUT_AFTER_SPD (회피 직후 0.70 으로 튀어나가 다음 튜브에 붙는 것 대비)
CAUT_AFTER_SPD = 0.45
CAUT_SPIN_BAN = 4.0        # 제자리 회전하다 걸리면 이 시간 동안 그 방향 회전 금지 (반대로 돎)
NARROW_SPD = 0.35          # 엔진이 '가까이 회피'(2 m만 뚫림)일 때 출력 상한 (엔진 0.50)
CAUT_L2_SEC = 12.0         # 조심 모드로 이만큼 못 빠져나가면 2단계: '좁은 틈 천천히 통과'
SQUEEZE_SAFE = 0.33        #   2단계에서 엔진 경로 옆 간격 (엔진 M5_SAFE 0.45 -> 통과 가능 틈 1.0 m -> 0.76 m)
SQUEEZE_BLOCK = 0.42       #   2단계 A* 막힘 거리 (엔진 0.55)
SQUEEZE_SPD = 0.22         #   2단계 출력 상한 (장애물 2.5 m 안일 때)
SQUEEZE_DONE_M = 3.0       #   조심 시작 지점보다 이만큼 전진하면 정상 모드 복귀
CAUT_RESET_SEC = 3.0
CAUT_MEM_SEC = 15.0        # 조심 모드 지도: 본 라이다 점을 이만큼 기억 (가려진 부표도 지도에 남음, 11/26)
CAUT_BLOCKS = (0.55, 0.45, 0.38)   # 지도 A* 막힘 여유 - 넓은 것부터 시도 (엔진 기본 0.55 = 통과 틈 1.1 m)
CAUT_LOOK = 0.8            # 경로에서 이만큼 앞 점을 조준
CAUT_LOCK_SEC = 0.0        # (A) 조심 모드 지도 경로가 고른 쪽(왼/오른)을 이 시간 동안 또는
CAUT_LOCK_M = 1.5          #     이만큼 전진할 때까지 유지 - 새 경로가 반대쪽이면 이전 경로 계속 (11/28 예선 1·2차: -65 -> +56 -> -81도 갈팡질팡)
                           #   기본 끔 (--lock 2 로 켬): 실제 배 운동 시뮬 86판 최장 접촉 끔 5.0초 / 2초 6.3 / 3초 7.9 / 6초 7.2 (11/28)
# (C) 진척 감시: 남은 거리가 PROG_SEC 동안 PROG_M 넘게 안 줄면 한 단계씩 풀어 줌. 줄면 바로 원래대로
PROG_SEC = 0.0             #   0 = 끔. 15 로 켜면 시뮬 narrow_gap 접촉 최장 9.5초/4판 중 3판 미완 (11/28) -> 기본 끔
PROG_M = 2.0
PROG_HALF_ADD = 1.0        #   1단계: 통로 반폭 +1 m (가장자리 틈 사용)
PROG_CAM_R, PROG_CAM_DEG = 2.0, 30.0   # 2단계: 카메라 가상 장애물은 정면 ±30도 2 m 안만
PROG_DRIVE_SPD = 0.30      #   3단계: 끝점 방향으로 저속 직진 (닿으면 접촉 가드가 끊음), PROG_DRIVE_SEC 뒤 1단계로 돌아가 다시
PROG_DRIVE_SEC = 8.0
PROG_MAX_LVL = 2           #   3단계(저속 직진)는 시뮬 narrow_gap 에서 부표를 계속 밀어 접촉 23회/최장 7.7초 -> 기본 2단계까지만
# (2) 멈췄거나 느린 상대 배 추월: 그 배 주변 + 앞쪽까지 '큰 가상 장애물'을 엔진에 넣어 크게 돌아가게 함.
#     배를 충분히 지나면 가상 장애물이 없어지고 엔진이 원래 선으로 끌어당김 (M5_XTE_K).
OVT_R = 0.6                # 상대 배 중심선에서 가상 장애물 반폭 (1.0 -> 0.6, 11/26: 넓으면 엔진이 '막힘'으로 보고 조심 모드로 기어감)
OVT_LANE = 1.9             # 추월 차선 = 상대 배 중심에서 옆으로 이 거리 (선체 사이 약 1 m)
OVT_EDGE = 0.6             # 추월 차선이 통로 경계(M5_HALF)에서 이만큼 안쪽이어야 그쪽으로 추월
OVT_SPD = 1.0              # 추월 중 출력 (최대) - 이겨야 하니까
OVT_EFF = 0.9              # 추월 가능 계산 때 내 최대 속도에 곱함 (차선 바꾸며 도는 동안 손실. 0.8 m/s 상대에 1.0 으로 계산하면 결승 직전 겨우 나란히 -> 접촉, 11/26)
OVT_MARGIN_M = 2.0         # 추월이 끝나고도 결승까지 이만큼 남아야 '앞지를 수 있음'
OVT_LOOK = 3.0             # 추월 차선 조준 앞 거리
OVT_FREE = 2.5             # 추월 방향으로 이만큼 뚫려 있어야 직접 조종 (아니면 엔진)
FOLLOW_GAP = 2.5           # 못 앞지르면 이 간격 유지하며 따라감 (부딪히지 않게)
FOLLOW_LAT = 1.4           # 상대 배가 내 진행선에서 옆으로 이 안일 때만 따라가기 감속 (선체 반폭 0.55+0.3 + 여유)
OPP_V_SEC = 3.0            # 상대 배 속도는 최근 이 시간 최대값으로 봄 (가려졌다 새 트랙으로 잡혀 속도 0 으로 보이는 것 방지)
OVT_PASS = 3.0             # 상대 배 앞으로 이만큼 더 지나야 복귀 시작
OVT_BEHIND = 1.0
OVT_AHEAD_MAX = 15.0       # 이 거리 안의 배만
OVT_LAT = 3.0              # 내 선에서 옆으로 이 안에 있는 배만
# (3) 가로지르는 배: 최근접 거리(CPA) 예측. 가속하면 충분히 앞으로 빠지면 최대 출력, 아니면 양보(감속)
CROSS_T = 10.0             # 이 시간 안에 (6 -> 10: 일찍 알아야 가속으로 먼저 지나갈 여지가 있음, 11/26)
CROSS_D = 1.5              #   이 거리보다 가까워질 예정이면 '충돌 위험'
CROSS_HOLD = 2.0           # 결정 유지 시간 (오락가락 방지)
YIELD_SPD = 0.15
# (4) 범퍼: 정면(±30도) 0.7 m 안에 뭐가 있으면 엔진이 뭐라 하든 전진 0 (회전만). 엔진 '경계 복귀'가 부표로 밀고 들어가던 것 방지 (11/26)
BUMPER_R = 0.7
BUMPER_DEG = 30.0
# (5) 카메라 빨간 물체 -> 가상 장애물 (11/27 16:24 연습: 물에 납작하게 뜬 주황 튜브를 라이다가 스캔 높이 아래라 못 보고
#     전진 0.70 그대로 박음. 서 있는 기둥·비스듬히 솟은 튜브는 라이다로 피함. 카메라(ZED)는 튜브를 잘 봄)
#     camera/detections 의 빨강(R) 또는 kind=wall 중 ZED 깊이(distance)가 있는 것만 씀. GPS 좌표로 CAM_RED_MEM 초 기억
#     -> 화면에서 벗어나 옆으로 스칠 때도 피함. 비 올 때 오탐이 문제였던 건 색 전부를 썼을 때 (AVOID_LIDAR_ONLY 근거) - 여긴 빨강만
CAM_RED = True             # 끄기: --no-cam
CAM_RED_COLORS = ('R', 'O')
CAM_RED_MIN, CAM_RED_MAX = 0.4, 8.0   # 이 거리(m) 안 탐지만 (ZED 깊이 최소 0.3 m)
CAM_RED_MEM = 8.0          # 화면에서 사라져도 이 시간 기억
CAM_SLOW_SPD = 0.0         # 카메라 빨간 점을 최근 CAM_SLOW_SEC 안에 봤으면 '튜브 밭 안' -> 전진 상한. 0 = 끔 (--cam-slow 0.5 로 켬)
                           #   시뮬(옆에서 나타나는 튜브는 재현 안 됨): 0.50 = 튜브 코스 53.7 -> 57.1초, 접촉 1 -> 2 -> 기본 끔 (완주 설정 유지)
CAM_SLOW_SEC = 3.0         #   (11/28 예선 3차: 옆에서 갑자기 나타난 튜브에 0.70 으로 붙음 - 라이다 X, 카메라는 1.2 m 에서 처음 봄)
CAM_VOBS_R = 0.0           # >0 이면 카메라 점이 있을 때 엔진 가상 장애물 반경(M5_VOBS_R 0.4)을 이 값으로 (튜브 지름 약 0.35)
# --cam-lite (11/28 예선 1차: 튜브 밭에서 카메라 점 60여 개 x 반경 0.4 x 8초 기억 -> 통로 전체가 막혀 95초 제자리 회전)
CAM_LITE = dict(mem=0.5, rng=4.0, r=0.15)   # 실측 튜브 밭 시뮬 4판: 기억 8초/반경 0.4 = 접촉 6·70초, 이 값 = 접촉 0·52.7초
CAM_RED_STEP = 0.3         # 벽(튜브)을 이 간격 점으로 채움
CAM_LOG_SEP = 1.5          # 로그용: 이미 기록한 빨간 물체에서 이 거리(m) 밖이면 새 물체로 한 줄 더 (주행엔 영향 없음)
CAM_RED_HALF = 0.6        # wall 아닌 빨강 탐지(양 끝 각도 없음)는 가운데에서 좌우 이만큼 튜브로 봄
CAM_FWD = 0.4              # 카메라가 GPS(배 중심)보다 앞에 달린 거리(m) - 실제 배에서 재서 맞출 것
V_PER_CMD = 1.2           # 전진 명령 1.0 일 때 속도(m/s) 초기 추정 - 주행 중 GPS 속도로 학습함 (KABOAT 실측 0.45 -> 0.73 m/s)

INSTANCE = None            # 엔터 입력 스레드가 찾을 RaceBrain

# 주행 리뷰 라이다 화면용 기록 (11/28 신규, 주행 판단엔 영향 없음). 끄기: --no-obs
OBS_REC = True
OBS_DT = 0.2               # 기록 간격 (초)
OBS_BIN_DEG = 2            # 라이다를 이 각도 칸마다 최소거리 하나로 (180칸)
OBS_MAX_R = 15.0           # 이 거리(m) 안만 기록


def obs_path_for(log):
    """올인원 이벤트 파일 이름에서 날짜시각을 따와 같은 이름의 allinone_obs_*.jsonl 경로.
    올인원 main 의 log 함수가 노드(self.evf)를 붙잡고 있어서 거기서 찾는다. 못 찾으면 None (기록 안 함)."""
    for c in (getattr(log, '__closure__', None) or ()):
        try:
            f = getattr(c.cell_contents, 'evf', None)
        except ValueError:
            continue
        name = getattr(f, 'name', '')
        if 'allinone_events_' in name:
            return name.replace('allinone_events_', 'allinone_obs_').rsplit('.', 1)[0] + '.jsonl'
    return None


def load_allinone(path):
    """올인원 소스를 네임스페이스로 읽음 (tour_run.py 와 같은 방식). __main__ 블록은 실행 안 됨."""
    path = os.path.expanduser(path)
    ns = {'__name__': 'kaboat_all_in_one', '__file__': path}
    src = open(path, encoding='utf-8').read()
    exec(compile(src, path, 'exec'), ns)
    return ns


def load_waypoints(cfg_path):
    ns = {}
    exec(open(os.path.expanduser(cfg_path), encoding='utf-8').read(), ns)
    return [tuple(p) for p in ns.get('RACE_WAYPOINTS', []) if p is not None]


def parse_wp(text):
    out = []
    for part in text.split(';'):
        part = part.strip()
        if part:
            try:
                la, lo = (float(x) for x in part.split(','))
            except ValueError:
                raise SystemExit(f'[오류] 좌표 형식이 이상함: "{part}"  -> "위도,경도;위도,경도" 숫자로 '
                                 f'(예: --wp "35.1125990,129.0497511;35.1127000,129.0499000"). '
                                 f'mark_wp.py 로 찍었으면 --wp "$(cat ~/race_wps_wp.txt)"')
            if not (-90 <= la <= 90 and -180 <= lo <= 180) or (la == 0.0 and lo == 0.0):
                raise SystemExit(f'[오류] 좌표 값이 이상함: {la}, {lo} (위도,경도 순서인지 / 0,0 아닌지 확인)')
            out.append((la, lo))
    return out


def make_race_brain(ns):
    """올인원 Brain 을 상속한 RaceBrain 클래스를 만든다 (ns = 올인원 네임스페이스)."""
    Brain = ns['Brain']
    wrap, haversine, bearing = ns['wrap'], ns['haversine'], ns['bearing']

    def gps_timeout():
        return ns['GPS_TIMEOUT']

    class RaceBrain(Brain):
        def __init__(self, targets, dock_sectors, cfg, order, log=print, waypoints=None):
            self.wps = list(waypoints or [])
            super().__init__(targets, dock_sectors, cfg, ['avoid'], log=log)
            arrive = ns['ARRIVE_R']
            if min(WP_R, FINAL_R) <= arrive:
                # 엔진은 ARRIVE_R 안에 들어오면 스스로 '미션 완료'로 끝내버림 -> 레이스 판정이 항상 먼저 걸리게
                self.log(f'[경고] 도달 반경(중간 {WP_R}, 최종 {FINAL_R})이 엔진 ARRIVE_R {arrive} 이하 -> 엔진이 먼저 끝낼 수 있음')
            self.go = False
            self.t_go = None
            self.leg = 0
            self.leg_start = None          # 현재 구간 시작점 (첫 구간 = 출발 순간 위치)
            self.race_pf = None            # 출발 직진 상태
            self.done_t = None
            self.last_cmd = (0.0, 0.0)
            self.leg_log = []              # (구간, 도달 경과초) 기록
            self.cg = {'slow0': None, 'phase': None, 'hist': []}   # 접촉 탈출 가드 상태
            from tactics import Tracker
            self.trk = Tracker()
            self._inj = []                 # 전술 레이어가 넣은 가상 장애물 (매 주기 새로)
            self.caut = {'since': None, 'last': None, 'along0': None, 'level': 0}
            self.cross = {'mode': None, 'until': 0.0, 'why': ''}
            self.ovt_ids = set()
            self.ovt = {'mode': None, 'id': None}
            self.v_per_cmd = V_PER_CMD
            self.cam_red = []              # 카메라가 본 빨간 물체 점 [위도, 경도, 마지막 본 시각]
            self._obs_f, self._obs_t, self._obs_n, self._obs_off = None, -1e9, 0, False
            self._obs_path = obs_path_for(log)   # allinone_events_<stamp>.txt 옆 allinone_obs_<stamp>.jsonl
            self._cam_objs = []            # 로그에 남긴 빨간 물체 위치 (물체당 한 줄)
            self._cam_t_used = None
            self.caut_end_t = -1e9         # 조심 모드 끝난 시각 (회피 직후 감속)
            self.cam_seen_t = -1e9         # 카메라 빨간 물체를 마지막으로 본 시각 (튜브 밭 감속)
            self.psi_hist = []             # (시각, 선수각) 최근 CG_DETECT_SEC - 걸림 판정용
            self.overshoots = 0            # 점을 지나쳐서 다시 돌아간 횟수
            self.reapp = False             # 지나친 점으로 돌아가려고 저속으로 돌려 세우는 중
            self.want_fwd = 0.0            # 범퍼가 막기 전 전진 명령 (걸림 판정용)
            self.opp_v = []                # (시각, 상대 배 진행 속도) 최근 OPP_V_SEC
            self.prog = {'t0': None, 'rem0': None, 'lvl': 0, 'lvl_t': 0.0}   # (C) 진척 감시
            global INSTANCE
            INSTANCE = self

        def set_scan(self, t, angles, ranges):
            """라이다 위치 보정: 선수 라이다 기준 (각, 거리) -> 배 중심 기준. 지워진 점(0)은 그대로 0."""
            if LIDAR_FWD:
                a2, r2 = [], []
                for a, r in zip(angles, ranges):
                    if r > 0.05:
                        x, y = LIDAR_FWD + r * math.cos(a), r * math.sin(a)
                        a2.append(math.atan2(y, x))
                        r2.append(math.hypot(x, y))
                    else:
                        a2.append(a)
                        r2.append(r)
                angles, ranges = a2, r2
            super().set_scan(t, angles, ranges)

        def _squeeze_raw(self):
            """조심 2단계(좁은 틈 천천히 통과) 중이면 True -> 엔진 라이다 기억(M5_MEM_SEC)을 잠깐 끔.
            기억을 켠 채면 부표 가장자리가 쌓여 0.8 m 틈이 더 좁아 보여 영영 못 지나감 (narrow_gap 180초 미완, 11/26).
            라이다 위치 보정은 끄지 않음: 중간에 끄면 조심 모드 지도에 보정 전/후 점이 섞여 부표가 두 겹으로 보임."""
            return TACTICS and self.caut['level'] == 2

        # 회피 엔진(_task_avoid_simple)이 'avoid' 미션 상태로 돌게 함. 좌표 유무는 웨이포인트로 판단
        def _has_coords(self, task):
            return task == 'avoid'

        # ---------- 출발 ----------
        def request_go(self, t):
            if self.go:
                return
            if not self.wps:
                self.log('[출발] 웨이포인트 없음 -> 출발 거부 (RACE_WAYPOINTS 또는 --wp 확인)')
                return
            self.go, self.t_go = True, t
            warn = '' if self.lat is not None else ' (경고: GPS 위치 아직 없음 - 시간 기준 직진부터)'
            self.log(f'★★★ 출발 신호 - 레이스 시작 (구간 {len(self.wps)}개){warn} ★★★')

        def _ready_info(self, t):
            gps = 'OK' if (self.lat is not None and t - self.t_gps <= gps_timeout()) else '없음'
            scan = 'OK' if t - self.t_scan < 0.5 else '없음'
            s = f'출발 대기 (엔터=출발) | GPS {gps}, 라이다 {scan}, 구간 {len(self.wps)}개'
            if self.lat is not None and self.wps and self.psi is not None:
                d, b = self._dist_brg(self.wps[0])
                s += f', 첫 점까지 {d:.1f} m, 방향 오차 {math.degrees(wrap(b - self.psi)):+.0f}°'
            return s

        # ---------- 공통 ----------
        def _elapsed(self, t):
            return t - self.t_go if self.t_go is not None else 0.0

        def _tag(self, t):
            n = len(self.wps)
            return f'[구간 {min(self.leg + 1, n)}/{n} {self._elapsed(t):.0f}초] '

        def _front_clear(self, max_r, half_deg):
            return not self._front_points(max_r=max_r, half_deg=half_deg, cam=False)

        def _next_leg(self, t, why):
            self.leg_log.append((self.leg, self._elapsed(t)))
            kind = '최종' if self.leg == len(self.wps) - 1 else '중간'
            self.log(f'{self._tag(t)}{kind}점 {self.leg + 1} 도달 ({why}) - {self._elapsed(t):.1f}초')
            self.leg_start = self.wps[self.leg]
            self.leg += 1
            self.pt = {}                  # 회피 엔진 상태(끼임 기록, A* 경로 등)는 구간마다 새로
            self.phase, self.t_phase = 'TASK', t
            # 조심 모드·걸림 복구도 구간 좌표(along/xte) 기준이라 새로 시작. 안 하면 이전 구간 along0 때문에
            # 새 구간에서 조심 2단계가 안 풀려 0.25 로 끝까지 기어감 (코드 리뷰 11/26)
            self.caut = {'since': None, 'last': None, 'along0': None, 'level': 0}
            self.cg['phase'], self.cg['slow0'] = None, None
            self.ovt = {'mode': None, 'id': None}
            self.psi_hist = []
            self.prog = {'t0': None, 'rem0': None, 'lvl': 0, 'lvl_t': 0.0}
            if self.leg >= len(self.wps):
                self.done_t = t
                over = self._elapsed(t) - TIME_LIMIT
                self.log(f'★★★ 완주 {self._elapsed(t):.1f}초' + (f' (제한 {over:.0f}초 초과)' if over > 0 else
                                                                 f' (남은 {-over:.0f}초)') + ' ★★★')

        def _overshot(self, t, s_pt, e_pt):
            """점을 반경 밖으로 지나쳤으면(구간 끝 + OVERSHOOT_M 넘어감) 지금 자리에서 그 점으로 구간을 다시 잡음.
            엔진 경로 후보는 '구간 방향 ±75도'라 지나친 점 쪽(뒤)으로는 절대 안 돌아감 -> 안 잡으면 끝없이 멀어짐
            (실제 배 운동 시뮬 rd:9: 최종점 옆 1.6 m 로 지나친 뒤 117 m 까지 계속 감, 11/28). 실제 배 회전 반경 약 6 m."""
            xte, along = self._xte(self.lat, self.lon, s_pt, e_pt)
            if along <= haversine(*s_pt, *e_pt) + OVERSHOOT_M:
                return False
            self.log(f'{self._tag(t)}점 {self.leg + 1} 을 옆 {xte:+.1f} m 로 지나침 (반경 밖) -> 지금 자리에서 그 점으로 다시 돌아감')
            self.leg_start = (self.lat, self.lon)
            self.pt = {}
            self.caut = {'since': None, 'last': None, 'along0': None, 'level': 0}
            self.cg['phase'], self.cg['slow0'] = None, None
            self.ovt = {'mode': None, 'id': None}
            self.overshoots += 1
            self.reapp = True
            return True

        def _reapp_turn(self, t, e_pt):
            """지나친 점 쪽으로 저속 선회. 다 돌았으면 None + 지금 자리에서 그 점까지 구간을 새로 잡음."""
            err = wrap(bearing(self.lat, self.lon, *e_pt) - self.psi)     # + = 점이 오른쪽
            if abs(err) > math.radians(REAPP_DEG):
                turn = -math.copysign(ns['MAX_TURN'], err)                # angular.z + = 왼쪽
                return REAPP_SPD, turn, f'지나친 점 {self.leg + 1} 쪽으로 저속 선회 ({math.degrees(err):+.0f}도 남음)'
            self.reapp = False
            self.leg_start = (self.lat, self.lon)
            self.pt = {}
            self.log(f'{self._tag(t)}점 {self.leg + 1} 쪽으로 돌아섬 -> 다시 접근')
            return None

        def _reached(self, s_pt, e_pt, final):
            d = haversine(self.lat, self.lon, *e_pt)
            if d <= (FINAL_R if final else WP_R):
                return f'{d:.1f} m 안'
            xte, along = self._xte(self.lat, self.lon, s_pt, e_pt)
            if along >= haversine(*s_pt, *e_pt):
                if not final and abs(xte) <= LINE_PASS_TOL:
                    return f'끝선 통과 (옆 {xte:+.1f} m)'
                if final and FINISH_HALF > 0 and abs(xte) <= FINISH_HALF:
                    return f'도착선 통과 (최종점 옆 {xte:+.1f} m)'
            return None

        def _eng_end(self, s_pt, e_pt):
            """엔진에 줄 구간 끝점. 최종 구간 + 도착선 모드면 최종점 너머 FINISH_EXT (진행선 연장)."""
            if FINISH_HALF > 0 and self.leg == len(self.wps) - 1:
                return ns['project'](*e_pt, bearing(*s_pt, *e_pt), FINISH_EXT)
            return e_pt

        def _corner_ahead(self, e_pt):
            """다음 구간이 크게 꺾이고 중간점이 가까우면 True."""
            if self.leg + 1 >= len(self.wps):
                return False
            if haversine(self.lat, self.lon, *e_pt) > CORNER_SLOW_M:
                return False
            turn = abs(wrap(bearing(*e_pt, *self.wps[self.leg + 1]) - bearing(*self.leg_start, *e_pt)))
            return turn >= math.radians(CORNER_SLOW_DEG)

        # ================= 전술 레이어 =================
        def _ll_on_line(self, s_pt, e_pt, along, xte):
            b = bearing(*s_pt, *e_pt)
            base = ns['project'](*s_pt, b, along)
            return ns['project'](*base, wrap(b + math.pi / 2), xte)      # xte + = 진행방향 오른쪽

        def _tactics_pre(self, t, s_pt, e_pt):
            """라이다 추적 갱신 + 느린/멈춘 배 주변에 큰 가상 장애물(추월용)."""
            if self.scan is None or t - self.t_scan > 0.5:
                return
            self.trk.update(t, self.lat, self.lon, self.psi, *self.scan)
            self._map_update()                                 # 조심 모드 A* 용 지도는 평소에도 쌓아 둠
            spd = getattr(self, 'spd', 0.0)
            if self.last_cmd[0] >= 0.4 and abs(self.last_cmd[1]) < 0.15 and spd > 0.2:
                self.v_per_cmd += 0.03 * (spd / self.last_cmd[0] - self.v_per_cmd)   # 명령->속도 비율 학습
            self._cam_red_update(t)
            self._ovt_decide(t, s_pt, e_pt)

        # ---------- 카메라 빨간 물체 ----------
        def _cam_red_update(self, t):
            """camera/detections 의 빨간 물체(튜브·벽)를 GPS 좌표 점으로 기억 (CAM_RED_MEM 초)."""
            if not CAM_RED or self.lat is None or self.psi is None:
                return
            t_d = getattr(self, 't_dets', -1e9)
            if t - t_d < 0.5 and self._cam_t_used != t_d:
                self._cam_t_used = t_d
                cam_ll = ns['project'](self.lat, self.lon, self.psi, CAM_FWD)
                k_la, k_lo = 111320.0, 111320.0 * math.cos(math.radians(self.lat))   # 0.25 m 병합 판정은 평면 근사로 (haversine 수천 번/프레임 방지)
                for d in (getattr(self, 'dets', None) or []):
                    if d.get('color') not in CAM_RED_COLORS and d.get('kind') != 'wall':
                        continue
                    dist = d.get('distance')
                    if not dist or not (CAM_RED_MIN < dist < CAM_RED_MAX):
                        continue                               # 깊이 없는 탐지는 안 씀 (위치를 모름)
                    self.cam_seen_t = t
                    if d.get('kind') == 'wall' and 'angle_left' in d and 'angle_right' in d:
                        aL, aR = d['angle_left'], d['angle_right']
                    else:
                        w = math.atan2(CAM_RED_HALF, dist)
                        aL, aR = d.get('angle', 0.0) + w, d.get('angle', 0.0) - w
                    n = max(1, int(dist * abs(wrap(aL - aR)) / CAM_RED_STEP))
                    for i in range(n + 1):
                        ang = aL + (aR - aL) * i / n
                        p = ns['project'](*cam_ll, wrap(self.psi - ang), dist)
                        for m in self.cam_red:
                            if ((p[0] - m[0]) * k_la) ** 2 + ((p[1] - m[1]) * k_lo) ** 2 < 0.0625:
                                m[2] = t
                                break
                        else:
                            self.cam_red.append([p[0], p[1], t])
                            # 새 물체마다 한 번 기록 (이미 기록한 물체에서 CAM_LOG_SEP 안이면 같은 물체) - 주행 리뷰가 횟수를 셈
                            objs = self._cam_objs
                            if all(haversine(p[0], p[1], o[0], o[1]) > CAM_LOG_SEP for o in objs):
                                objs.append((p[0], p[1]))
                                self.log(f'{self._tag(t)}카메라 빨간 물체 발견 #{len(objs)} ({dist:.1f} m, '
                                         f'{math.degrees(d.get("angle", 0.0)):+.0f}도) -> 가상 장애물로 피함')
            self.cam_red = [m for m in self.cam_red if t - m[2] < CAM_RED_MEM][-400:]

        def _cam_red_pts(self, max_r, half_deg):
            """카메라 빨간 점 중 배 중심 기준 max_r 안, 정면 ±half_deg 안 [(각 왼쪽+, 거리)]."""
            out = []
            for la, lo, _ in self.cam_red:
                d, b = self._dist_brg((la, lo))
                a = -wrap(b - self.psi)
                if d < max_r and abs(a) <= math.radians(half_deg):
                    out.append((a, d))
            return out

        def _boats(self):
            """추적기의 '배' 중 카메라가 빨간 물체로 본 자리(1.2 m 안)는 뺌 - 뜬 튜브가 흔들리며 보였다 안 보였다 해서
            움직이는 배로 오판 (11/27 16:24 연습 +35초 '추월 #174')."""
            bs = self.trk.boats()
            if not bs or not self.cam_red or self.trk.lat0 is None:
                return bs
            pts = [self.trk.to_xy(m[0], m[1]) for m in self.cam_red]
            return [tr for tr in bs if all(math.hypot(tr.x - px, tr.y - py) > 1.2 for px, py in pts)]

        def _ovt_decide(self, t, s_pt, e_pt):
            """앞서 가는 배를 앞지를 수 있는지 계산해서 '추월(PASS)' / '따라가기(FOLLOW)' 결정.
            앞지르기 = 내 최대 속도로 (간격 + 상대 앞 OVT_PASS + 배 길이) 만큼 따라잡는 데 필요한 거리가
            남은 구간 거리 안에 들어오면 함. 한 번 정하면 지나칠 때까지 유지 (오락가락 방지)."""
            b = bearing(*s_pt, *e_pt)
            dx, dy = math.sin(b), math.cos(b)
            xte_me, al_me = self._xte(self.lat, self.lon, s_pt, e_pt)
            L = haversine(*s_pt, *e_pt)
            half = ns['M5_HALF']
            o = self.ovt
            caps, lead = [], None
            for tr in self._boats():
                xte_t, al_t = self._xte(*self.trk.to_ll(tr.x, tr.y), s_pt, e_pt)
                v_al = tr.vx * dx + tr.vy * dy
                gap = al_t - al_me
                # 추월 중인 배는 내가 앞서도(상대 앞 OVT_PASS 까지) 계속 붙잡음. 안 그러면 나란히 선 순간 놓치고
                # 엔진이 상대 바로 앞으로 끼어듦 (시뮬 ahead_0.7: 간격 0.12 m, 11/26)
                behind = OVT_PASS + 1.0 if (o['mode'] == 'PASS' and o['id'] == tr.id) else OVT_BEHIND
                if not (-behind < gap < OVT_AHEAD_MAX and abs(xte_t - xte_me) < OVT_LAT + (1.0 if behind > OVT_BEHIND else 0.0)):
                    continue
                info = dict(id=tr.id, xte=xte_t, al=al_t, v=max(0.0, v_al), gap=gap, age=t - tr.first_t)
                if o['mode'] == 'PASS' and o['id'] == tr.id:
                    lead = info
                elif gap > 0.0 and (lead is None or (lead['id'] != o['id'] and gap < lead['gap'])):
                    lead = info
                if o['mode'] != 'FOLLOW' or o['id'] != tr.id:
                    # 추월 중이거나 느린 배: 몸통 + 앞쪽까지 가상 장애물 (엔진이 앞으로 끼어들지 않게)
                    a0, a1 = al_t - OVT_BEHIND, al_t + OVT_PASS + max(0.0, v_al) * 2.0
                    a = a0
                    while a <= a1 + 1e-6:
                        k = -OVT_R
                        while k <= OVT_R + 1e-6:
                            caps.append(self._ll_on_line(s_pt, e_pt, a, xte_t + k))
                            k += 0.3
                        a += 0.5
            cam = [(m[0], m[1]) for m in self.cam_red] if CAM_RED else []
            if self.prog['lvl'] >= 2 and cam:                  # (C) 2단계: 정면 가까운 것만
                keep = []
                for p in cam:
                    d, b = self._dist_brg(p)
                    if d < PROG_CAM_R and abs(wrap(b - self.psi)) <= math.radians(PROG_CAM_DEG):
                        keep.append(p)
                cam = keep
            inj = set(self._inj)                               # set: 카메라 점 수백 개 x 가상 장애물 수백 개 리스트 비교가 매 주기 돌던 것
            vobs = [v for v in self.pt.get('vobs', []) if v not in inj]
            self.pt['vobs'] = vobs + caps + cam
            self._inj = caps + cam
            if lead is None:
                if o['mode'] and t - o.get('seen', t) > 1.5:
                    self.log(f'{self._tag(t)}추월 대상 #{o["id"]} 안 보임 -> 정상 주행')
                    o.update(mode=None, id=None)
                return
            o['seen'] = t
            self.ovt_ids.add(lead['id'])
            # 상대 속도 = 최근 OPP_V_SEC 동안 본 최대값. 장애물 사이로 가려졌다 다시 잡히면 새 트랙(속도 0)이라
            # '멈춘 배'로 보고 최대 출력 추월을 걸어 부표밭에서 들이받음 (북항 사진 배치 + 빠른 상대, 11/28)
            if lead['age'] >= 1.0:
                self.opp_v.append((t, lead['v']))
            self.opp_v = [z for z in self.opp_v if t - z[0] <= OPP_V_SEC]
            lead['v'] = max([lead['v']] + [z[1] for z in self.opp_v])
            if o['mode'] == 'PASS' and o['id'] == lead['id']:
                if al_me > lead['al'] + OVT_PASS:
                    self.log(f'{self._tag(t)}추월 완료 #{lead["id"]} (상대 {lead["al"] - al_me:+.1f} m) -> 원래 선으로 복귀')
                    o.update(mode=None, id=None, done=lead['id'])
                else:
                    o.update(lead)
                return
            if o.get('done') == lead['id'] and lead['gap'] < 0.5:
                return                                         # 방금 지나친 배
            # ---- 앞지를 수 있나? ----
            v_me = self.v_per_cmd * OVT_SPD * OVT_EFF
            rel = v_me - lead['v']
            need = lead['gap'] + OVT_PASS + 1.0
            d_need = v_me * need / rel if rel > 0.1 else 1e9
            # 남은 거리 = 이번 구간 나머지 + 남은 구간 전부 (구간 끝만 보면 중간점 직전마다 '추월 불가'가 됨, 대회장 시뮬 11/27)
            rem = L - al_me - OVT_MARGIN_M
            for k in range(self.leg + 1, len(self.wps)):
                rem += haversine(*self.wps[k - 1], *self.wps[k])
            side = None
            if d_need <= rem:
                pref = 1.0 if xte_me <= lead['xte'] else -1.0  # 이미 있는 쪽 먼저 (+1 왼쪽 = xte 작은 쪽)
                for sd in (pref, -pref):
                    lane = lead['xte'] - sd * OVT_LANE
                    if abs(lane) <= half - OVT_EDGE:
                        side = sd
                        break
            why = (f'#{lead["id"]} 앞 {lead["gap"]:.1f} m, 상대 {lead["v"]:.2f} m/s vs 내 최대 {v_me:.2f} m/s -> '
                   f'따라잡는 데 {min(d_need, 999):.0f} m 필요 / 남은 {rem:.0f} m')
            if side is not None:
                o.update(lead, mode='PASS', side=side, lane=lead['xte'] - side * OVT_LANE, t0=t)
                self.log(f'{self._tag(t)}추월 결정: {why}, {"왼" if side > 0 else "오른"}쪽 차선(옆 {o["lane"]:+.1f} m)으로 최대 출력')
            else:
                if o['mode'] != 'FOLLOW' or o['id'] != lead['id']:
                    self.log(f'{self._tag(t)}추월 불가 -> 따라가기: {why}' + (' (옆 차선 없음)' if d_need <= rem else ''))
                o.update(lead, mode='FOLLOW')

        def _ovt_drive(self, t, s_pt, e_pt):
            """추월 차선(상대 배 옆 OVT_LANE)으로 최대 출력. 그쪽 길이 막혔으면 None (엔진에 맡김)."""
            o = self.ovt
            xte_me, al_me = self._xte(self.lat, self.lon, s_pt, e_pt)
            b_line = bearing(*s_pt, *e_pt)
            brg_lane = wrap(b_line + math.atan2(o['lane'] - xte_me, OVT_LOOK))
            th_lane = -wrap(brg_lane - self.psi)
            paths = self._m5_paths(s_pt, e_pt, th_lane, xte_me)
            ok = [z for z in paths if z[1] >= OVT_FREE]
            if not ok:
                return None
            prev = o.get('th_prev', th_lane)
            th, hit, _ = min(ok, key=lambda z: abs(wrap(z[0] - th_lane)) + 0.3 * abs(wrap(z[0] - prev)))
            if abs(wrap(th - th_lane)) > math.radians(35):
                return None                                    # 추월 차선 쪽이 막힘 (부표 등)
            o['th_prev'] = th
            mt = ns['MAX_TURN']
            turn = max(-mt, min(mt, ns['M5_TURN_K'] * th))
            fwd = OVT_SPD if hit >= ns['M5_LOOK'] - 1e-6 else ns['M5_SPEED']
            side = '왼' if o['side'] > 0 else '오른'
            return fwd, turn, (f'추월 #{o["id"]} {side}쪽 차선 {o["lane"]:+.1f} m (나 {xte_me:+.1f}, '
                               f'상대 앞 {o["al"] - al_me:+.1f} m) {math.degrees(th):+.0f}도 출력 {fwd:.2f}')

        def _cross_check(self, t):
            """가로지르는 배와 충돌 예상이면 'BOOST'(가속해서 먼저 통과) 또는 'YIELD'(감속 양보)."""
            c = self.cross
            spd = getattr(self, 'spd', 0.0)
            mx, my = self.trk.to_xy(self.lat, self.lon)
            hx, hy = math.sin(self.psi), math.cos(self.psi)
            v_now = (spd * hx, spd * hy)
            v_max = max(spd, self.v_per_cmd * 1.0)
            worst = None
            for tr in self._boats():
                if tr.speed < 0.3:
                    continue
                if (tr.vx * hx + tr.vy * hy) / tr.speed > math.cos(math.radians(45)):
                    continue                                   # 같은 방향으로 가는 배 = 추월 쪽에서 처리
                px, py = tr.x - mx, tr.y - my

                def cpa(vme):
                    rvx, rvy = tr.vx - vme[0], tr.vy - vme[1]
                    v2 = rvx * rvx + rvy * rvy
                    tc = 0.0 if v2 < 1e-6 else -(px * rvx + py * rvy) / v2
                    return tc, math.hypot(px + rvx * tc, py + rvy * tc)
                tc, dc = cpa(v_now)
                if not (0.0 < tc < CROSS_T and dc < CROSS_D):
                    continue
                # 두 진행선이 만나는 점까지: 내가 최대 출력으로 '교차점 + 여유'를 지나는 시각 vs 상대가 '교차점 - 여유'에 닿는 시각
                wx, wy = tr.vx / tr.speed, tr.vy / tr.speed
                det = wx * hy - hx * wy
                mode = None
                if abs(det) > 0.3:                             # 진행선이 충분히 엇갈림 (평행에 가까우면 아래 CPA 기준)
                    a = (wx * py - px * wy) / det              # 내 진행선 위 교차점까지 거리
                    bb = (hx * py - hy * px) / det             # 상대 진행선 위 교차점까지 거리
                    if a > 0 and bb > 0:
                        clear_me = (a + CROSS_D + 0.5) / v_max
                        arrive_them = (bb - CROSS_D) / tr.speed
                        mode = 'BOOST' if clear_me < arrive_them else 'YIELD'
                        why = (f'#{tr.id} 교차점까지 나 {a:.1f} m / 상대 {bb:.1f} m, '
                               f'최대 출력이면 {clear_me:.1f}초에 통과 vs 상대 {arrive_them:.1f}초 도착')
                if mode is None:
                    tcb, dcb = cpa((v_max * hx, v_max * hy))
                    mode = 'BOOST' if (dcb >= CROSS_D * 1.3 or tcb <= 0) else 'YIELD'
                    why = f'#{tr.id} {tc:.1f}초 뒤 {dc:.1f} m 예상, 가속 시 {dcb:.1f} m'
                if worst is None or dc < worst[0]:
                    worst = (dc, mode, why)
            if worst:
                if c['mode'] != worst[1]:
                    self.log(f'{self._tag(t)}가로지르는 배: {worst[2]} -> {"최대 가속으로 먼저 통과" if worst[1] == "BOOST" else "감속 양보"}')
                c.update(mode=worst[1], until=t + CROSS_HOLD, why=worst[2])
            elif c['mode'] and t > c['until']:
                self.log(f'{self._tag(t)}가로지르는 배 위험 해소')
                c['mode'] = None
            return c['mode']

        def _cautious(self, t, s_pt, e_pt):
            """밀지 않는 조심 모드: 가장 깊이 뚫린 방향으로 천천히, 없으면 제자리 회전."""
            cs = self.caut
            xte, along = self._xte(self.lat, self.lon, s_pt, e_pt)
            if cs['since'] is None:
                cs.update(since=t, along0=along, level=1)
                self.log(f'{self._tag(t)}앞에 뚫린 길 없음 -> 조심 모드 (밀고 가기 대신 천천히 탐색)')
            if cs['level'] == 1 and t - cs['since'] > CAUT_L2_SEC:
                cs['level'] = 2
                self.log(f'{self._tag(t)}조심 모드 {CAUT_L2_SEC:.0f}초 -> 2단계: 옆 간격 {SQUEEZE_SAFE} m 로 좁은 틈 천천히 통과')
            cs['last'] = t
            if 'ref' in self.pt:
                self.pt['ref'] = (t, self.lat, self.lon)       # 엔진 끼임 타이머(밀며 비키기)가 안 돌게
            th_goal = -wrap(bearing(self.lat, self.lon, *e_pt) - self.psi)
            paths = self._m5_paths(s_pt, e_pt, th_goal, xte)
            ok = [z for z in paths if z[1] >= CAUT_GO]
            max_turn = ns['MAX_TURN']

            def drive(th, hit, what):
                if abs(th) <= math.radians(30):
                    turn = max(-max_turn, min(max_turn, ns['M5_TURN_K'] * th))
                    return CAUT_SPD, turn, f'조심 - {what} {math.degrees(th):+.0f}도로 천천히 (앞 {hit:.1f} m)'
                return self._spin_fwd(), self._caut_spin(t, th), f'조심 - {what} {math.degrees(th):+.0f}도 쪽으로 제자리 회전'

            # ⓪ 지금까지 본 부표 '지도'로 A* 경로를 짜서 그 길을 천천히 따라감 (촘촘한 부표밭 대비)
            plan = self._caut_plan(t, s_pt, e_pt)
            if plan:
                th, blk = plan
                if abs(th) <= math.radians(35):
                    turn = max(-max_turn, min(max_turn, ns['M5_TURN_K'] * th))
                    return CAUT_SPD, turn, f'조심 - 지도 경로(여유 {blk:.2f} m) {math.degrees(th):+.0f}도로 천천히'
                return self._spin_fwd(), self._caut_spin(t, th), f'조심 - 지도 경로 {math.degrees(th):+.0f}도 쪽으로 제자리 회전'

            # ① 목표 쪽(±30도)으로 뚫린 길이 있으면 그쪽으로 천천히
            fwd_ok = [z for z in ok if abs(wrap(z[0] - th_goal)) <= math.radians(30)]
            if fwd_ok:
                th, hit, _ = min(fwd_ok, key=lambda z: abs(wrap(z[0] - th_goal)))
                return drive(th, hit, '앞 틈')
            # ② 없으면 한쪽으로 '정해서' 부표줄을 따라 옆으로 가며 틈을 찾음 (좌우 오락가락 금지)
            half = ns['M5_HALF']
            if cs.get('side') is None:
                cs['side'] = self._m5_open_side(s_pt, e_pt, xte)
                cs['flips'] = 0
            side = cs['side']                                  # +1 왼쪽 (xte 감소 방향)
            if (side > 0 and xte < -(half - 0.8)) or (side < 0 and xte > half - 0.8):
                cs['side'] = side = -side                      # 통로 끝까지 갔으면 반대쪽으로 한 번
                cs['flips'] += 1
                self.log(f'{self._tag(t)}조심 - 통로 끝까지 틈 없음 -> {"왼" if side > 0 else "오른"}쪽으로 방향 바꿈')
                if cs['flips'] >= 2 and cs['level'] < 2:
                    cs['level'] = 2
                    self.log(f'{self._tag(t)}양쪽 다 틈 없음 -> 2단계: 옆 간격 {SQUEEZE_SAFE} m 로 좁은 틈 천천히 통과')
            th_des = -wrap(wrap(bearing(*s_pt, *e_pt) - side * math.radians(70)) - self.psi)
            if ok:
                th, hit, _ = min(ok, key=lambda z: abs(wrap(z[0] - th_des)))
                if abs(wrap(th - th_des)) <= math.radians(40):
                    return drive(th, hit, f'{"왼" if side > 0 else "오른"}쪽으로 줄 따라')
            # 목표 방향이 거의 뒤(150도 넘음)면 +-180 경계에서 회전 방향이 매 주기 뒤집혀 제자리에서 떨기만 함 -> 정한 쪽으로 고정
            tdir = math.copysign(1.0, th_des) if abs(th_des) < math.radians(150) else side
            return self._spin_fwd(), self._caut_spin(t, tdir), f'조심 - {"왼" if side > 0 else "오른"}쪽 줄 따라가려고 회전'

        def _spin_fwd(self):
            """제자리 회전 때 전진: 최근 CG_DETECT_SEC 동안 실제로 SPIN_MIN_DPS 보다 덜 돌았으면 CAUT_SPIN_FWD (실제 배는 전진 0 이면 잘 안 돎)."""
            ph = self.psi_hist
            if CAUT_SPIN_FWD <= 0 or len(ph) < 2 or ph[-1][0] - ph[0][0] < 0.8:
                return 0.0
            rate = abs(wrap(ph[-1][1] - ph[0][1])) / (ph[-1][0] - ph[0][0])
            return CAUT_SPIN_FWD if rate < math.radians(SPIN_MIN_DPS) else 0.0

        def _caut_spin(self, t, want):
            """조심 모드 제자리 회전 방향. 그 방향으로 돌다 걸린 직후(CAUT_SPIN_BAN 초)는 반대로 돎.
            (뱃머리 라이다는 옆구리에 붙은 부표를 못 봐서 같은 쪽으로 또 돌며 접촉이 이어짐 - dense_field 5.7초, 11/26)"""
            d = math.copysign(1.0, want)
            ban = self.caut.get('spin_ban')
            if ban and t < ban[1] and d == ban[0]:
                d = -d
            return d * CAUT_TURN

        def _map_update(self):
            """라이다 점을 통로 좌표 '지도'(pt['mem'])에 쌓음. 엔진의 기억 함수를 CAUT_MEM_SEC 로 잠깐 켜서 씀.
            엔진 회피 자체는 계속 '지금 스캔'만 봄 (M5_MEM_SEC 원래 값 유지)."""
            s_pt, e_pt = self.leg_start, self.wps[self.leg]
            with self._cmem():
                saved = ns['M5_MEM_SEC']
                ns['M5_MEM_SEC'] = CAUT_MEM_SEC
                try:
                    self._m5_update_mem(s_pt, e_pt)
                finally:
                    ns['M5_MEM_SEC'] = saved
            # 배로 판정된 물체 자리 + 지나온 자리(꼬리)의 점은 두 지도 모두에서 뺌
            # (움직이던 배의 꼬리가 기억 지도에 '벽'으로 남아 추월 길을 막던 문제, 11/26)
            boats = self._boats()
            if boats:
                cur, tail = [], []
                for tr in boats:
                    xte_b, al_b = self._xte(*self.trk.to_ll(tr.x, tr.y), s_pt, e_pt)
                    cur.append((al_b, xte_b))
                    for _, x, y in tr.trail[:-1]:
                        xb, ab = self._xte(*self.trk.to_ll(x, y), s_pt, e_pt)
                        tail.append((ab, xb))
                for key in ('cmem', 'mem'):
                    mem = self.pt.get(key, {})
                    for k in [k for k, v in mem.items()
                              if any(math.hypot(v[0] - a, v[1] - x) < 1.2 for a, x in cur)
                              or any(math.hypot(v[0] - a, v[1] - x) < 0.9 for a, x in tail)]:
                        del mem[k]

        @contextlib.contextmanager
        def _cmem(self):
            """조심 모드 지도(pt['cmem'], 15초)를 잠깐 엔진 기억 자리(pt['mem'])에 끼워 넣음.
            엔진 자체 기억(M5_MEM_SEC, 2초)과 섞이면 엔진 회피가 15초 지도(움직이는 배 꼬리 포함)를 보게 됨 (11/26)."""
            p = self.pt
            eng = (p.get('mem'), p.get('mem_t'))
            p['mem'], p['mem_t'] = p.get('cmem', {}), p.get('cmem_t')
            try:
                yield
            finally:
                p['cmem'], p['cmem_t'] = p['mem'], p.get('mem_t')
                p['mem'], p['mem_t'] = eng
                if p['mem'] is None:
                    del p['mem']

        def _caut_plan(self, t, s_pt, e_pt):
            """지도 위 A*. 막힘 여유를 CAUT_BLOCKS 순서로 줄여가며 처음 찾은 경로의 CAUT_LOOK 앞 점 방향(배 기준 각) 반환."""
            cs = self.caut
            if t - cs.get('route_t', -1e9) >= 0.5:
                cs['route_t'] = t
                old = (cs.get('route'), cs.get('route_blk'))
                cs['route'] = None
                L = haversine(*s_pt, *e_pt)
                saved = (ns['M5_MEM_SEC'], ns['M5_ASTAR_BLOCK'], ns['M5_ASTAR_SOFT'])
                with self._cmem():
                    try:
                        ns['M5_MEM_SEC'] = CAUT_MEM_SEC            # A* 가 지금 스캔 대신 쌓인 지도를 쓰게
                        for blk in CAUT_BLOCKS:
                            ns['M5_ASTAR_BLOCK'], ns['M5_ASTAR_SOFT'] = blk, blk + 0.35
                            r = self._m5_astar(s_pt, e_pt, L)
                            if r:
                                cs['route'], cs['route_blk'] = r, blk
                                break
                    finally:
                        ns['M5_MEM_SEC'], ns['M5_ASTAR_BLOCK'], ns['M5_ASTAR_SOFT'] = saved
                self._caut_lock(t, s_pt, e_pt, old)
                if cs['route'] and cs.get('route_log') != cs['route_blk']:
                    cs['route_log'] = cs['route_blk']
                    self.log(f'{self._tag(t)}조심 - 지도로 경로 찾음 (부표 여유 {cs["route_blk"]:.2f} m) -> 그 길로 천천히')
            route = cs.get('route')
            if not route:
                return None
            A0, X0, _ = self._m5_frame(s_pt, e_pt)
            tgt = route[-1]
            for A, X in route:
                if A >= A0 - 0.3 and math.hypot(A - A0, X - X0) >= CAUT_LOOK:
                    tgt = (A, X)
                    break
            brg = wrap(bearing(*s_pt, *e_pt) + math.atan2(tgt[1] - X0, tgt[0] - A0))
            return -wrap(brg - self.psi), cs['route_blk']

        def _route_side(self, route, s_pt, e_pt):
            """경로가 지금 자리에서 어느 쪽(+1/-1)으로 비켜 가는지. 거의 곧장이면 0."""
            A0, X0, _ = self._m5_frame(s_pt, e_pt)
            xs = [X for A, X in route if A0 - 0.3 <= A <= A0 + 3.0]
            if not xs:
                return 0
            d = sum(xs) / len(xs) - X0
            return 0 if abs(d) < 0.3 else (1 if d > 0 else -1)

        def _caut_lock(self, t, s_pt, e_pt, old):
            """(A) 방향 고정: 고른 쪽을 CAUT_LOCK_SEC / CAUT_LOCK_M 동안 유지."""
            cs = self.caut
            if not CAUT_LOCK_SEC or not cs.get('route'):
                return
            side = self._route_side(cs['route'], s_pt, e_pt)
            along = self._xte(self.lat, self.lon, s_pt, e_pt)[1]
            lk = cs.get('lock')
            live = lk and t - lk[1] < CAUT_LOCK_SEC and along - lk[2] < CAUT_LOCK_M
            if live and side and lk[0] and side != lk[0] and old[0]:
                cs['route'], cs['route_blk'] = old                  # 반대쪽 새 경로 무시, 고른 쪽 계속
                return
            if side and (not live or not lk[0]):
                if not lk or lk[0] != side:
                    self.log(f'{self._tag(t)}조심 - {"왼" if side > 0 else "오른"}쪽 길로 정함 ({CAUT_LOCK_SEC:.0f}초 / {CAUT_LOCK_M:.0f} m 고정)')
                cs['lock'] = (side, t, along)

        # ---------- (C) 진척 감시 ----------
        def _progress(self, t, e_real):
            pg = self.prog
            rem = haversine(self.lat, self.lon, *e_real)
            if pg['t0'] is None:
                pg.update(t0=t, rem0=rem, lvl=0)
                return
            if rem < pg['rem0'] - PROG_M:
                if pg['lvl']:
                    self.log(f'{self._tag(t)}진척 생김 ({pg["rem0"] - rem:.1f} m) -> 원래 설정으로')
                pg.update(t0=t, rem0=rem, lvl=0)
            elif pg['lvl'] == 3 and t - pg['lvl_t'] > PROG_DRIVE_SEC:
                pg.update(lvl=1, lvl_t=t, t0=t, rem0=rem)
                self.log(f'{self._tag(t)}진척 감시 - 직진 {PROG_DRIVE_SEC:.0f}초로도 안 됨 -> 1단계부터 다시')
            elif t - pg['t0'] > PROG_SEC and pg['lvl'] < PROG_MAX_LVL:
                pg.update(lvl=pg['lvl'] + 1, lvl_t=t, t0=t, rem0=rem)
                what = {1: f'통로 반폭 +{PROG_HALF_ADD:.0f} m', 2: f'카메라 장애물 정면 ±{PROG_CAM_DEG:.0f}도 {PROG_CAM_R:.0f} m 안만',
                        3: f'끝점 방향 저속({PROG_DRIVE_SPD:.2f}) 직진'}[pg['lvl']]
                self.log(f'{self._tag(t)}진척 없음 {PROG_SEC:.0f}초 (남은 {rem:.1f} m) -> {pg["lvl"]}단계: {what}')

        def _prog_drive(self, t, e_real):
            fwd, turn = self._steer_to(bearing(self.lat, self.lon, *e_real), PROG_DRIVE_SPD)
            return min(fwd, PROG_DRIVE_SPD), turn, f'진척 없음 3단계 - 끝점 방향 저속 직진 ({PROG_DRIVE_SEC - (t - self.prog["lvl_t"]):.0f}초 남음)'

        def _caut_reset_check(self, t, s_pt, e_pt):
            cs = self.caut
            if cs['since'] is None:
                return
            along = self._xte(self.lat, self.lon, s_pt, e_pt)[1]
            passed = along > cs['along0'] + SQUEEZE_DONE_M
            if passed and self._front_clear(3.5, 35):
                pass                                           # 덩어리를 지나 앞이 트임 -> 바로 정상 주행 (지도 경로 고집하다 끝까지 기어가던 문제)
            elif t - cs['last'] < CAUT_RESET_SEC:
                return
            if cs['level'] == 1 or passed:
                self.log(f'{self._tag(t)}조심 모드 끝 ({along - cs["along0"]:+.1f} m 진행) -> 정상 주행')
                self.caut_end_t = t
                cs.update(since=None, last=None, along0=None, level=0, side=None, flips=0, route=None)

        def _shape(self, fwd, turn, e_pt, t=None, keep=False):
            """엔진 출력 위에 레이스용 속도만 얹는다. 회전 명령은 엔진 값 그대로."""
            note = ''
            cross = self._cross_check(t) if (TACTICS and t is not None) else None
            if cross == 'BOOST':
                fwd = 1.0
                note = f' | 가로지르는 배 - 최대 가속 ({self.cross["why"]})'
            elif cross == 'YIELD':
                fwd = min(fwd, YIELD_SPD)
                note = f' | 가로지르는 배 - 양보 감속 ({self.cross["why"]})'
            elif keep:
                pass                                           # 추월 중: 추월 출력 그대로 (가속 판정이 0.85 로 낮추지 않게)
            elif self.caut['level'] == 2 and self._front_points(max_r=2.5, half_deg=70, cam=False):
                fwd = min(fwd, SQUEEZE_SPD)
                note = ' | 좁은 틈 천천히'
            elif self.caut['level'] == 0 and (fwd >= ns['M5_SPEED'] - 1e-6 and abs(turn) <= BOOST_MAX_TURN
                    and self._front_clear(BOOST_CLEAR_M, BOOST_HALF_DEG)
                    and not self._cam_red_pts(BOOST_CLEAR_M + 0.5, BOOST_HALF_DEG)):   # 라이다에 안 보이는 튜브 쪽으로 가속 금지
                if self._corner_ahead(e_pt):
                    note = ' | 코너 앞 - 가속 안 함'
                else:
                    fwd = RACE_SPEED
                    note = f' | 가속 {RACE_SPEED:.2f}'
            if (CAM_RED and CAM_SLOW_SPD > 0 and t is not None and cross != 'BOOST'
                    and t - self.cam_seen_t < CAM_SLOW_SEC and fwd > CAM_SLOW_SPD):
                fwd = CAM_SLOW_SPD                             # 튜브 밭 안: 옆에서 갑자기 나타나는 튜브 대비
                note += f' | 튜브 밭 - 감속 {CAM_SLOW_SPD:.2f}'
            if (CAUT_AFTER_SEC > 0 and t is not None and cross != 'BOOST' and self.caut['level'] == 0
                    and t - self.caut_end_t < CAUT_AFTER_SEC and fwd > CAUT_AFTER_SPD):
                fwd = CAUT_AFTER_SPD
                note += f' | 조심 모드 직후 - 감속 {CAUT_AFTER_SPD:.2f}'
            mt = ns['MAX_TURN']
            if (TURN_SLOW_SPD > 0 and cross != 'BOOST' and getattr(self, 'spd', 0.0) > TURN_SLOW_V
                    and abs(turn) >= 0.9 * mt and fwd > TURN_SLOW_SPD):
                fwd = TURN_SLOW_SPD                            # 최대로 꺾는 중 = 반경이 모자람 -> 속도를 줄여 반경을 줄임
                note += f' | 크게 꺾는 중 - 감속 {TURN_SLOW_SPD:.2f}'
            # 회전 여유: x*400 + |z|*200 <= 400 이어야 PWM 1900 에서 회전이 안 잘림 (thruster_output 변환식 기준)
            lim = 1.0 - 0.5 * abs(turn)
            if fwd > lim:
                fwd = lim
                note += f' | 회전 여유로 전진 {lim:.2f}'
            return fwd, turn, note

        def _contact_guard(self, t, s_pt, e_pt):
            """걸림(전진 명령 + 속도 0)이 CG_DETECT_SEC 이어지면 후진 -> 열린 쪽 회전. 복구 중이면 명령, 아니면 None."""
            if not CONTACT_GUARD:
                return None
            g = self.cg
            if g['phase'] == 'BACK':
                gone = haversine(*g['pin'], self.lat, self.lon)
                if t < g['back_until'] and (CG_BACK_M <= 0 or gone < CG_BACK_M):
                    return CG_BACK_SPD, 0.0, f'걸림 복구 - 후진 {gone:.2f}/{CG_BACK_M:.1f} m ({g["back_until"] - t:.1f}초 남음)'
                g['phase'], g['spin_until'] = 'SPIN', t + CG_SPIN_SEC
            side_kr = '왼' if g.get('side', 1) > 0 else '오른'
            if g['phase'] == 'SPIN':
                if t < g['spin_until'] and not self._front_clear(1.5, 20):
                    return 0.0, g['side'] * CG_SPIN_TURN, f'걸림 복구 - {side_kr}쪽으로 회전 {g["spin_until"] - t:.1f}초 남음'
                if g.get('shift_m', 0.0) > 0:
                    g['phase'], g['shift_until'] = 'SHIFT', t + CG_SHIFT_MAX
                    g['xte0'] = self._xte(self.lat, self.lon, s_pt, e_pt)[0]
                else:
                    g['phase'] = 'END'
            if g['phase'] == 'SHIFT':
                xte = self._xte(self.lat, self.lon, s_pt, e_pt)[0]
                moved = abs(xte - g['xte0'])
                ahead_blocked = not self._front_clear(0.8, 25)
                # 옆 이동 중에도 안 움직이면 = 붙은 부표(라이다에 안 보임)를 밀고 있음 -> 1초 만에 중단 (가드가 스스로 접촉을 늘리지 않게)
                if getattr(self, 'spd', 0.0) < CG_SPD and t - (g['shift_until'] - CG_SHIFT_MAX) > 1.0:
                    g['shift_slow'] = g.get('shift_slow') or t
                else:
                    g['shift_slow'] = None
                pinned = g['shift_slow'] is not None and t - g['shift_slow'] > 1.0
                if moved < g['shift_m'] and t < g['shift_until'] and not ahead_blocked and not pinned:
                    aim = wrap(bearing(*s_pt, *e_pt) - g['side'] * math.radians(CG_SHIFT_DEG))   # side +1 = 왼쪽
                    fwd, turn = self._steer_to(aim, CG_SHIFT_SPD)
                    return fwd, turn, f'걸림 복구 - {side_kr}쪽으로 옆 이동 {moved:.1f}/{g["shift_m"]:.1f} m'
                g['phase'] = 'END'
            if g['phase'] == 'END':
                g['phase'], g['slow0'] = None, None
                if 'ref' in self.pt:
                    self.pt['ref'] = (t, self.lat, self.lon)   # 엔진 자체 끼임 타이머도 새로 시작
                self.pt['esc'] = None
                self.log(f'{self._tag(t)}걸림 복구 끝 -> 엔진 주행 재개')
                return None
            if t - self.t_go < CG_ARM_SEC:
                return None
            if TACTICS and self.cross['mode'] == 'YIELD':
                # 일부러 감속 양보 중 = 느린 게 정상. 실제 배는 0.15 명령이면 ~0.1 m/s 라 걸림으로 오판하고
                # 상대 배 지나간 자리에 가상 장애물까지 남김 (코드 리뷰 11/26)
                g['slow0'] = None
                return None
            spd = getattr(self, 'spd', 0.0)
            # 걸림 = 움직이라는 명령(전진 >= CG_CMD 또는 회전 >= 0.3)인데 배가 가지도(GPS 속도) 돌지도(INS 선수각) 않음.
            # 제자리 회전 중 부표에 걸린 경우까지 잡음 (2026-11-26 시뮬: 조심 모드 회전 중 12초 접촉)
            # 범퍼가 전진을 0 으로 막은 것도 '움직이라는 명령'으로 봄 (엔진/조심 모드는 앞으로 가려는데 부표에 붙어 범퍼만 걸린 채
            # 회전 명령 0.27/0.40 을 오가면 걸림 타이머가 매번 초기화돼 74.6초 접촉 - 실제 배 운동 시뮬 dense_field, 11/28)
            asked = max(self.last_cmd[0], self.want_fwd) >= CG_CMD or abs(self.last_cmd[1]) >= 0.3
            # '안 돎' = 최근 CG_DETECT_SEC 동안 선수각 '순' 변화가 작음 (좌우로 떨기만 하는 것도 안 도는 것으로 봄)
            ph = self.psi_hist
            net_yaw = abs(wrap(ph[-1][1] - ph[0][1])) if len(ph) > 1 else 0.0
            not_turning = net_yaw < math.radians(CG_YAW_DPS * CG_DETECT_SEC)
            if asked and spd < CG_SPD and not_turning:
                if g['slow0'] is None:
                    g['slow0'] = t
                if t - g['slow0'] < CG_DETECT_SEC:
                    return None
            else:
                g['slow0'] = None
                return None
            # ---- 걸림 확정 ----
            here = (self.lat, self.lon)
            xte = self._xte(self.lat, self.lon, s_pt, e_pt)[0]
            side = self._m5_open_side(s_pt, e_pt, xte)
            same = [h for h in g['hist'] if haversine(*h['pos'], *here) < CG_SAME_R]
            shift = 0.0
            if len(same) == 1:
                side = -same[-1]['side']                     # 2번째: 반대쪽 한 번 시도
            elif len(same) >= 2:
                half = ns['M5_HALF']
                side = 1.0 if (half + xte) >= (half - xte) else -1.0   # 3번째부터: 통로 여유 큰 쪽 고정 (xte>0 = 오른쪽에 있음)
                shift = CG_SHIFT_M + 0.7 * (len(same) - 2)
            g['hist'].append({'pos': here, 'side': side})
            if TACTICS and self.caut['since'] is not None:
                shift = 0.0                                    # 조심 모드 중엔 눈 감고 옆 이동 안 함 -> 후진·회전 뒤 지도 경로로 (서로 싸우던 문제, 11/26)
                if abs(self.last_cmd[0]) < 0.05 and abs(self.last_cmd[1]) >= 0.3:
                    d = math.copysign(1.0, self.last_cmd[1])    # 제자리 회전하다 걸림 -> 그 방향 잠깐 금지, 복구 회전도 반대로
                    self.caut['spin_ban'] = (d, t + CAUT_SPIN_BAN)
                    side = -d
                self.caut['route_t'] = -1e9                    # 새 가상 장애물 반영해 경로 바로 다시 계산
            g['shift_m'] = shift
            vo = ns['project'](self.lat, self.lon, self.psi, ns['M5_VOBS_AHEAD'])   # 막힌 곳 = 엔진 가상 장애물로 등록
            vobs = self.pt.setdefault('vobs', [])
            if all(haversine(*vo, *v) > 0.6 for v in vobs):
                vobs.append(vo)
            rear = [r for a, r in zip(*self.scan) if 0.05 < r < CG_REAR_CLEAR and abs(a) > math.radians(155)] \
                if self.scan is not None else []
            back = 0.0 if rear else CG_BACK_SEC
            g.update(phase='BACK', back_until=t + back, side=side, pin=here)
            self.log(f'{self._tag(t)}걸림 감지 (명령 {self.last_cmd[0]:.2f}, 속도 {spd:.2f} m/s, '
                     f'{CG_DETECT_SEC:.1f}초) -> {"후진 " + str(back) + "초 후 " if back else "뒤 막혀 후진 생략, "}'
                     f'{"왼" if side > 0 else "오른"}쪽 회전 ({"같은 자리 " + str(len(same) + 1) + "번째" if same else "열린 쪽"})')
            return self._contact_guard(t, s_pt, e_pt)

        # ---------- 메인 ----------
        def step(self, t):
            r = self._step_race(t)
            if OBS_REC:
                try:
                    self._obs_write(t, r)
                except Exception as ex:                  # 기록 실패가 주행을 멈추면 안 됨
                    if not getattr(self, '_obs_err', False):
                        self._obs_err = True
                        self.log(f'[기록] 장애물 스냅샷 기록 실패 -> 끔 ({ex})')
            return r

        # ---------- 주행 리뷰용 장애물 스냅샷 (주행 판단에는 안 씀) ----------
        def _obs_write(self, t, r):
            """OBS_DT 마다 한 줄: 배 기준(x 앞, y 왼쪽, m) 라이다 2도 칸 최소거리 + 카메라 빨간 점 + 추적 물체."""
            if self._obs_off or t - self._obs_t < OBS_DT:
                return
            self._obs_t = t
            if self._obs_f is None:
                path = self._obs_path
                if not path:
                    self._obs_off = True
                    return
                self._obs_f = open(path, 'w', encoding='utf-8')
                self.log(f'[기록] 장애물 스냅샷 -> {path} ({OBS_DT:.1f}초마다, 주행 리뷰 라이다 화면용)')
            now = datetime.datetime.now()
            rec = {'ts': now.strftime('%H:%M:%S.%f')[:11], 'go': self.go,
                   'lat': self.lat, 'lon': self.lon,
                   'psi': round(math.degrees(self.psi), 1) if self.psi is not None else None,
                   'cmd': [round(r[0], 2), round(r[1], 2)]}
            nb = int(360 / OBS_BIN_DEG)
            bins = [0] * nb
            if self.scan is not None and t - self.t_scan < 1.0:
                for a, d in zip(*self.scan):
                    if 0.05 < d < OBS_MAX_R:
                        k = int((math.degrees(a) + 180.0) / OBS_BIN_DEG) % nb
                        cm = int(d * 100)
                        if bins[k] == 0 or cm < bins[k]:
                            bins[k] = cm
            rec['scan'] = bins                            # 칸 k = -180 + k*OBS_BIN_DEG 도 (왼쪽 +), cm, 0 = 없음
            if self.lat is not None and self.psi is not None:
                cam = []
                for la, lo, seen in self.cam_red:
                    d, b = self._dist_brg((la, lo))
                    if d < OBS_MAX_R:
                        a = -wrap(b - self.psi)
                        cam.append([round(d * math.cos(a), 2), round(d * math.sin(a), 2), round(t - seen, 1)])
                rec['cam'] = cam                          # [앞, 왼쪽, 마지막으로 본 뒤 지난 초] - CAM_RED_MEM 넘으면 지워짐
                trk = []
                if self.trk.lat0 is not None:
                    mx, my = self.trk.to_xy(self.lat, self.lon)
                    for tr in self.trk.tracks:
                        dx, dy = tr.x - mx, tr.y - my
                        d = math.hypot(dx, dy)
                        if d < OBS_MAX_R + 5:
                            a = -wrap(math.atan2(dx, dy) - self.psi)
                            trk.append([tr.id, round(d * math.cos(a), 2), round(d * math.sin(a), 2),
                                        round(tr.speed, 2), 1 if self.trk.is_boat(tr) else 0])
                rec['trk'] = trk                          # [번호, 앞, 왼쪽, 속도 m/s, 배 판정]
            self._obs_f.write(json.dumps(rec, separators=(',', ':')) + '\n')
            self._obs_n += 1
            if self._obs_n % 25 == 0:
                self._obs_f.flush()

        def _step_race(self, t):
            self.t_now = t
            if not self.go:
                return 0.0, 0.0, self._ready_info(t)
            if self.done_t is not None:
                return 0.0, 0.0, f'완주 ({self.done_t - self.t_go:.1f}초) - 정지'

            # ---- 출발 직진 ----
            if self.race_pf is None:
                self.race_pf = {'t0': t, 'p0': (self.lat, self.lon) if self.lat is not None else None}
            pf = self.race_pf
            if not pf.get('done'):
                if pf['p0'] is None and self.lat is not None:
                    pf['p0'] = (self.lat, self.lon)
                gone = haversine(*pf['p0'], self.lat, self.lon) if (pf['p0'] and self.lat is not None) else None
                blocked = not self._front_clear(1.5, 30)
                if PRE_M <= 0 or blocked or (gone is not None and gone >= PRE_M - 0.1) or t - pf['t0'] > PRE_MAX_SEC:
                    pf['done'] = True
                    why = '앞 막힘' if blocked else (f'{gone:.1f} m' if gone is not None else f'{t - pf["t0"]:.0f}초')
                    self.log(f'[출발] 직진 끝 ({why}) -> 구간 주행')
                else:
                    prog = f'{gone:.1f} m' if gone is not None else f'{t - pf["t0"]:.1f}초'
                    self.last_cmd = (PRE_SPEED, 0.0)
                    return PRE_SPEED, 0.0, f'출발 직진 {prog} / {PRE_M:.1f} m'

            # ---- GPS 끊김: 짧으면 버팀, 길면 정지 ----
            gps_age = t - self.t_gps
            if self.lat is None or gps_age > gps_timeout():
                if self.lat is not None and gps_age <= GPS_COAST_SEC:
                    g = self._guard()
                    if g:
                        return max(0.0, g[0]), g[1], f'{self._tag(t)}GPS 끊김 {gps_age:.1f}초 - 라이다로 비킴'
                    fwd = max(0.0, self.last_cmd[0]) * GPS_COAST_FWD   # 걸림 후진 중에 끊겨도 안 보이는 뒤로 계속 후진하지 않게
                    return fwd, 0.0, f'{self._tag(t)}GPS 끊김 {gps_age:.1f}/{GPS_COAST_SEC:.0f}초 - 마지막 방향 직진'
                return 0.0, 0.0, f'{self._tag(t)}GPS 없음 {min(gps_age, 999):.0f}초 - 정지 대기'

            if self.leg_start is None:
                self.leg_start = (self.lat, self.lon)
                self.phase, self.t_phase = 'TASK', t
                self.log(f'{self._tag(t)}첫 구간 시작점 = 현재 위치 {self.lat:.6f}, {self.lon:.6f}')

            # ---- 구간 도달 판정 (엔진의 종료점 정지 로직보다 먼저) ----
            final = self.leg == len(self.wps) - 1
            s_pt, e_pt = self.leg_start, self.wps[self.leg]
            why = self._reached(s_pt, e_pt, final)
            if why:
                self._next_leg(t, why)
                if self.done_t is not None:
                    self.last_cmd = (0.0, 0.0)
                    return 0.0, 0.0, '완주 - 정지'
                s_pt, e_pt = self.leg_start, self.wps[self.leg]
            elif self._overshot(t, s_pt, e_pt):
                s_pt = self.leg_start
            e_real = e_pt
            e_pt = self._eng_end(s_pt, e_real)                 # 엔진·전술용 끝점 (도착선 모드면 최종점 너머)
            if PROG_SEC > 0:
                self._progress(t, e_real)

            self.psi_hist.append((t, self.psi))
            while self.psi_hist and t - self.psi_hist[0][0] > CG_DETECT_SEC:
                self.psi_hist.pop(0)

            # ---- 전술: 물체 추적 + 추월용 가상 장애물 ----
            if TACTICS:
                self._tactics_pre(t, s_pt, e_pt)

            # ---- 접촉 탈출 가드 (엔진보다 먼저) ----
            cg = self._contact_guard(t, s_pt, e_pt)
            if cg:
                self.last_cmd = (cg[0], cg[1])
                self.want_fwd = max(0.0, cg[0])
                return cg[0], cg[1], self._tag(t) + cg[2]

            # ---- 회피 엔진 (올인원 미션5 그대로. 조심 2단계에서만 옆 간격을 잠깐 좁혀서 부름) ----
            saved = None
            if TACTICS and self.caut['since'] is not None and 'ref' in self.pt:
                self.pt['ref'] = (t, self.lat, self.lon)       # 조심 모드 중엔 엔진의 '밀며 비키기'를 막음 (걸림은 가드가 처리)
            vr, hb = ns['M5_VOBS_R'], ns['M5_HALF']
            if self.prog['lvl'] >= 1:
                ns['M5_HALF'] = hb + PROG_HALF_ADD                 # (C) 1단계부터: 통로 넓힘
            if CAM_VOBS_R > 0 and self.cam_red:
                ns['M5_VOBS_R'] = CAM_VOBS_R                   # 카메라 튜브 점을 작게 (끼임 자리 가상 장애물도 같이 작아짐)
            if self._squeeze_raw():
                saved = (ns['M5_SAFE'], ns['M5_ASTAR_BLOCK'], ns['M5_MEM_SEC'])
                ns['M5_SAFE'], ns['M5_ASTAR_BLOCK'], ns['M5_MEM_SEC'] = SQUEEZE_SAFE, SQUEEZE_BLOCK, 0.0
            try:
                r = self._reapp_turn(t, e_real) if self.reapp else None
                if r is None and self.prog['lvl'] >= 3:
                    r = self._prog_drive(t, e_real)
                if r:
                    fwd, turn, info = r
                else:
                    s_pt = self.leg_start
                    e_pt = self._eng_end(s_pt, e_real)
                    fwd, turn, info = self._task_avoid_simple(t, s_pt, e_pt)
                if TACTICS and not r:
                    # 조심 모드 중이고 지도 경로가 있으면 엔진 선택 대신 경로를 끝까지 따라감
                    # (엔진은 지금 스캔만 봐서 가려진 부표 쪽을 '뚫렸다'고 보고 다시 덩어리로 들어감 - rd:20, 11/26)
                    if self.caut['since'] is not None and self.caut.get('route') and not info.startswith('끼임'):
                        fwd, turn, info = self._cautious(t, s_pt, e_pt)
                    elif info.startswith('밀고 감'):
                        fwd, turn, info = self._cautious(t, s_pt, e_pt)
                    elif info.startswith('가까이 회피'):
                        fwd = min(fwd, NARROW_SPD)
                        info += f' | 좁음 - 감속 {NARROW_SPD:.2f}'
                    # 추월 결정됐으면 추월 차선으로 직접 최대 출력 (엔진은 상태 유지를 위해 위에서 그대로 돌림)
                    if self.ovt['mode'] == 'PASS' and self.caut['since'] is None:
                        r = self._ovt_drive(t, s_pt, e_pt)
                        if r:
                            fwd, turn, info = r
            finally:
                ns['M5_VOBS_R'], ns['M5_HALF'] = vr, hb
                if saved:
                    ns['M5_SAFE'], ns['M5_ASTAR_BLOCK'], ns['M5_MEM_SEC'] = saved
            if TACTICS:
                self._caut_reset_check(t, s_pt, e_pt)
            fwd, turn, note = self._shape(fwd, turn, e_real, t, keep=info.startswith('추월'))
            xte_me, al_me = self._xte(self.lat, self.lon, s_pt, e_pt)
            if TACTICS and self.ovt['mode'] == 'FOLLOW' and abs(self.ovt['xte'] - xte_me) < FOLLOW_LAT:
                # 못 앞지르는 배가 내 진행선 위에 있을 때만: 그 배 속도에 맞추고 FOLLOW_GAP 간격 유지 (뒤에서 들이받지 않게)
                # 옆 차선에서 나란히 가는 배 때문에 감속하지 않음 (동시 출발 직후 출력 0 으로 서던 문제, 11/27)
                o = self.ovt
                gap = o['al'] - al_me
                v_t = max(0.0, o['v'] + 0.4 * (gap - FOLLOW_GAP))
                cap = v_t / max(self.v_per_cmd, 0.3)
                if fwd > cap:
                    fwd = cap
                    note += f' | 따라가기 #{o["id"]} (간격 {gap:.1f} m, 상대 {o["v"]:.2f} m/s) 전진 {fwd:.2f}'
            self.want_fwd = fwd
            if TACTICS and fwd > 0:
                near = self._front_points(max_r=BUMPER_R, half_deg=BUMPER_DEG, cam=False)
                # 카메라 빨간 점은 배 중심 기준 거리 -> 뱃머리(약 0.5 m 앞) 기준 범퍼 거리로 맞춤
                near += [(a, d - 0.5) for a, d in self._cam_red_pts(BUMPER_R + 0.5, BUMPER_DEG)]
                if near:
                    a, r = min(near, key=lambda z: z[1])
                    fwd = 0.0
                    if abs(turn) < 0.25:                   # 회전도 거의 없으면 열린 쪽으로 돌림 (막힌 쪽 반대)
                        turn = -0.4 if a > 0 else 0.4
                    note += f' | 범퍼: 정면 {r:.2f} m - 전진 멈춤'
            self.last_cmd = (fwd, turn)
            return fwd, turn, self._tag(t) + info + note

    return RaceBrain


ns_half = [None]              # 로그용: 실제 쓰는 통로 반폭


def race_preflight(wps, opts=''):
    """올인원 preflight 대신 쓰는 레이스 점검 출력 (같은 인자 모양)."""
    def _pf(T, docks, cfg, order, corridor, hold_sec, orbit_r, hd_off_deg, log):
        log('========== 레이스 점검 ==========')
        if not wps:
            log('  [경고] 웨이포인트 없음 -> 출발 안 됨. field_config 의 RACE_WAYPOINTS 또는 --wp')
        for i, p in enumerate(wps):
            log(f'  {"최종" if i == len(wps) - 1 else "중간"}점 {i + 1}: {p[0]:.7f}, {p[1]:.7f}')
        log(f'  가속 {RACE_SPEED:.2f} (정면 ±{BOOST_HALF_DEG:.0f}° {BOOST_CLEAR_M:.0f} m 비었을 때) / '
            f'도달 반경 중간 {WP_R:.1f} m, 최종 {FINAL_R:.1f} m / 출발 직진 {PRE_M:.1f} m @ {PRE_SPEED:.2f}')
        log(f'  GPS 끊김 버티기 {GPS_COAST_SEC:.0f}초 / 출발: 터미널에서 엔터')
        if opts:
            log(f'  실행 옵션: {opts}')
        log(f'  적용값: 출력 {RACE_SPEED:.2f}, 통로 반폭 {ns_half[0]}, 카메라 {"끔" if not CAM_RED else f"기억 {CAM_RED_MEM}초 / {CAM_RED_MAX} m / 반경 {CAM_VOBS_R or 0.4}"}, '
            f'튜브 밭 감속 {CAM_SLOW_SPD if CAM_SLOW_SPD > 0 else "끔"}, 도착선 {FINISH_HALF if FINISH_HALF > 0 else "끔"}, '
            f'방향 고정 {CAUT_LOCK_SEC or "끔"}, 조심 회전 전진 {CAUT_SPIN_FWD}, 진척 감시 {PROG_SEC or "끔"}, 가드 {"켬" if CONTACT_GUARD else "끔"}, 전술 {"켬" if TACTICS else "끔"}')
        log('==================================')
        return []
    return _pf


def set_cam_lite(on=True):
    global CAM_RED_MEM, CAM_RED_MAX, CAM_VOBS_R
    if on:
        CAM_RED_MEM, CAM_RED_MAX, CAM_VOBS_R = CAM_LITE['mem'], CAM_LITE['rng'], CAM_LITE['r']
    else:
        CAM_RED_MEM, CAM_RED_MAX, CAM_VOBS_R = 8.0, 8.0, 0.0


def stdin_go_thread(clock):
    def run():
        try:
            for _ in sys.stdin:
                if INSTANCE is not None:
                    INSTANCE.request_go(clock())
        except Exception:
            pass
    th = threading.Thread(target=run, daemon=True)
    th.start()
    return th


def main():
    global RACE_SPEED, WP_R, FINAL_R, PRE_M, PRE_SPEED, GPS_COAST_SEC, CONTACT_GUARD, LIDAR_FWD, TACTICS, CAM_RED, OBS_REC, FINISH_HALF, CAUT_LOCK_SEC, CAUT_LOCK_M, CAM_SLOW_SPD, CAUT_SPIN_FWD
    ap = argparse.ArgumentParser(description='북항 레이스 주행 (회피 엔진 = 올인원 미션5)')
    ap.add_argument('--allinone', default=ALLINONE_PATH)
    ap.add_argument('--wp', default='', help='"위도,경도;위도,경도" - 주면 field_config 대신 사용')
    ap.add_argument('--speed', type=float, default=RACE_SPEED)
    ap.add_argument('--wp-r', type=float, default=WP_R)
    ap.add_argument('--final-r', type=float, default=FINAL_R)
    ap.add_argument('--pre', type=float, default=PRE_M)
    ap.add_argument('--pre-speed', type=float, default=PRE_SPEED)
    ap.add_argument('--coast', type=float, default=GPS_COAST_SEC)
    ap.add_argument('--half', type=float, default=0.0, help='통로 반폭(m) = 엔진 M5_HALF. 0 = 올인원 값')
    ap.add_argument('--no-guard', action='store_true', help='접촉 탈출 가드 끄기')
    ap.add_argument('--no-tactics', action='store_true', help='전술 레이어(조심 모드/추월/가로지르기) 끄기')
    ap.add_argument('--no-cam', action='store_true', help='카메라 빨간 물체(누운 튜브) 회피 끄기')
    ap.add_argument('--xte-k', type=float, default=0.0, help='통로 중심선으로 끌어당기는 세기 = 엔진 M5_XTE_K (올인원 0.5). 0 = 올인원 값')
    ap.add_argument('--finish-half', type=float, default=FINISH_HALF, help='최종점 도착선 반폭(m). 0 = 반경 판정만')
    ap.add_argument('--lock', type=float, default=0.0, help='조심 모드 방향 고정 시간(초), 거리는 그 절반 m. 0 = 끔')
    ap.add_argument('--cam-slow', type=float, default=CAM_SLOW_SPD, help='카메라 튜브를 최근 3초 안에 봤으면 전진 상한. 0 = 끔')
    ap.add_argument('--spin-fwd', type=float, default=CAUT_SPIN_FWD, help='조심 모드 회전 때(실제로 안 돌 때) 전진 출력. 0 = 제자리 회전')
    ap.add_argument('--cam-lite', action='store_true', help='카메라: 기억 0.5초, 4 m 안만, 점 반경 0.15 (튜브 밭 대비)')
    ap.add_argument('--lidar-fwd', type=float, default=LIDAR_FWD, help='라이다가 배 중심보다 앞에 달린 거리(m). 0 = 보정 끔')
    ap.add_argument('--mem', type=float, default=MEM_SEC, help='엔진 라이다 점 기억(초). 0 = 끔')
    ap.add_argument('--no-obs', action='store_true', help='주행 리뷰용 장애물 스냅샷(allinone_obs_*.jsonl) 기록 끄기')
    opts_line = ' '.join(sys.argv[1:])
    args, rest = ap.parse_known_args()
    CONTACT_GUARD = not args.no_guard
    TACTICS = not args.no_tactics
    CAM_RED = not args.no_cam
    OBS_REC = not args.no_obs
    if args.cam_lite:
        set_cam_lite()
    FINISH_HALF = args.finish_half
    CAM_SLOW_SPD = args.cam_slow
    CAUT_SPIN_FWD = args.spin_fwd
    CAUT_LOCK_SEC, CAUT_LOCK_M = args.lock, args.lock / 2.0
    LIDAR_FWD = args.lidar_fwd
    sys.argv = [sys.argv[0]] + rest          # --ros-args 이하는 rclpy 로

    RACE_SPEED, WP_R, FINAL_R = args.speed, args.wp_r, args.final_r
    PRE_M, PRE_SPEED, GPS_COAST_SEC = args.pre, args.pre_speed, args.coast

    ns = load_allinone(args.allinone)
    if args.half > 0:
        ns['M5_HALF'] = args.half
    if args.xte_k > 0:
        ns['M5_XTE_K'] = args.xte_k
    ns['M5_MEM_SEC'] = args.mem                # -p m5_mem_sec:= 를 따로 주면 올인원 main 에서 그 값이 이김
    cfg_path = os.path.expanduser(os.environ.get('KABOAT_FIELD_CONFIG', ns['FIELD_CONFIG_PATH']))
    if args.wp:
        wps = parse_wp(args.wp)
    else:
        try:
            wps = load_waypoints(cfg_path)
        except Exception as ex:
            print(f'[경고] 좌표 파일 읽기 실패 ({cfg_path}): {ex}')
            wps = []

    RaceBrain = make_race_brain(ns)

    def brain_factory(targets, dock_sectors, cfg, order, log=print):
        return RaceBrain(targets, dock_sectors, cfg, order, log=log, waypoints=wps)

    ns['Brain'] = brain_factory               # 올인원 main() 이 이걸로 Brain 을 만든다
    ns['TASK_ORDER'] = ['avoid']
    ns_half[0] = ns['M5_HALF']
    ns['preflight'] = race_preflight(wps, opts_line or '(없음)')

    import time
    stdin_go_thread(time.time)
    print('엔터를 치면 출발합니다 (출발 신호에 맞춰서).')
    ns['main']()


if __name__ == '__main__':
    main()
