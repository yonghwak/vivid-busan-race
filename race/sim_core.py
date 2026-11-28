#!/usr/bin/env python3
"""
레이스 시뮬 코어 - ROS 없이 RaceBrain(주행 로직 + 올인원 회피 엔진)을 돌린다.

배 모델 (단순 운동학, 실제 선체 응답 아님):
  - 속도 = fwd x 1.0 m/s 로 1초 지연, 회전율 = turn x 1.2 rad/s
  - 선체 = 배 축 위 원 3개 (선수 +0.35, 중앙, 선미 -0.35 m, 반경 0.3) = 대략 1.0 x 0.6 m 카타마란
  - 부딪히면 그 틱 이동을 취소하고 속도 0 (부표에 '걸려서' 밀고 있는 상태를 흉내)
  - 라이다는 실제처럼 '선수'(+0.4 m)에 있고, 0.45 m 보다 가까운 점은 0 으로 지움 (scan_min_range)
    -> 붙어 있는 부표가 라이다에서 사라지는 실제 현상까지 재현
접촉 = 선체와 장애물 간격 0.10 m 이하. 연속 접촉 시간을 잰다 (대회: 10초 이상이면 실격).
"""
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import race_run as rr  # noqa: E402

ALLINONE = os.environ.get('RACE_ALLINONE', os.path.join(HERE, '..', 'reference', 'allinone_final.py'))
NS = rr.load_allinone(ALLINONE)
NS['M5_MEM_SEC'] = rr.MEM_SEC          # 레이스 기본값 (race_run main 과 같게)
RaceBrain = rr.make_race_brain(NS)
wrap = NS['wrap']

LAT0, LON0 = 35.1000, 129.0400
M_LAT = 111320.0
M_LON = 111320.0 * math.cos(math.radians(LAT0))
DT = 0.1
HULL = ((0.35, 0.3), (0.0, 0.3), (-0.35, 0.3))   # (배 축 위치, 반경) - 화면 표시용
HULL_HALF, HULL_R = 0.35, 0.3                    # 충돌 판정용 캡슐 (축 반길이, 반경)
LIDAR_FWD = 0.4
SCAN_MIN = 0.45
CONTACT_GAP = 0.10


def to_ll(x, y):
    return LAT0 + y / M_LAT, LON0 + x / M_LON


def seg_dist(px, py, ax, ay, bx, by):
    dx, dy = bx - ax, by - ay
    L2 = dx * dx + dy * dy
    u = 0.0 if L2 == 0 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / L2))
    return math.hypot(px - ax - u * dx, py - ay - u * dy)


class Mover:
    """움직이는 장애물 (상대 보트). path = [(x, y), ...] 를 speed 로 따라가고 끝에서 멈춤."""
    def __init__(self, path, speed, r=0.5, delay=0.0):
        self.path, self.speed, self.r, self.delay = list(path), speed, r, delay
        self.x, self.y = path[0]
        self.k = 1
        self.t = 0.0

    def step(self, dt):
        self.t += dt
        if self.t < self.delay or self.k >= len(self.path):
            return
        tx, ty = self.path[self.k]
        d = math.hypot(tx - self.x, ty - self.y)
        s = self.speed * dt
        if d <= s:
            self.x, self.y = tx, ty
            self.k += 1
        else:
            self.x += (tx - self.x) / d * s
            self.y += (ty - self.y) / d * s


class Sim:
    def __init__(self, wps_xy, obstacles=(), walls=(), movers=(), x=0.0, y=0.0, psi=0.0, log=None,
                 noise=True, seed=1, low=(), cam=True):
        import random
        self.rnd = random.Random(seed)
        self.noise = noise                  # GPS 위치 σ 3 cm, 선수각 σ 0.3°, 속도 σ 0.02 m/s (추적기 가짜 속도 시험용)
        self.min_clear_mover = 99.0
        self.x, self.y, self.psi, self.v = x, y, psi, 0.0
        self.x0, self.y0 = x, y             # 출발 위치 (화면 표시용)
        self.obs = list(obstacles)          # [(x, y, 반경)]
        # 물에 납작하게 뜬 주황 튜브 [(x1, y1, x2, y2)]: 부딪히지만 라이다엔 안 보임 (스캔 높이 아래), 카메라엔 빨강 '벽'으로 보임
        # 2026-11-27 연습 16:24: 납작한 튜브만 못 보고 박음, 서 있는 기둥·비스듬히 솟은 튜브는 피함
        self.low = list(low)
        self.low_circ = [c for seg in self.low for c in _boom(*seg)]
        self.cam = cam                      # 배 카메라 (ZED) 모의 - 빨간 물체를 color R / kind wall 로 발행
        self.walls = list(walls)            # [(x1, y1, x2, y2)]
        self.movers = list(movers)
        self.wps_xy = list(wps_xy)
        self.logs = []
        self._log_cb = log

        def _log(m):
            self.logs.append(m)
            if self._log_cb:
                self._log_cb(m)
        self.brain = RaceBrain({}, {}, {}, ['avoid'], log=_log, waypoints=[to_ll(*p) for p in wps_xy])
        self.t = 1000.0
        self.gps_on = True
        self.hist = []                      # (t, fwd, turn, v, x, y, info)
        self.min_clear = 99.0
        self.contact = 0.0                  # 지금 이어지는 접촉 시간
        self.contact_max = 0.0
        self.contact_events = 0
        self.last_scan = ([], [])

    # ---------- 기하 ----------
    def circles(self):
        """부딪히는 것 전부 (낮은 튜브 포함)."""
        return ([(o[0], o[1], o[2]) for o in self.obs] + self.low_circ
                + [(m.x, m.y, m.r) for m in self.movers])

    def lidar_circles(self):
        """라이다에 보이는 것 (낮은 튜브 제외)."""
        return [(o[0], o[1], o[2]) for o in self.obs] + [(m.x, m.y, m.r) for m in self.movers]

    CAM_FWD, CAM_HALF_DEG, CAM_MIN, CAM_MAX = 0.4, 50.0, 0.4, 8.0
    V_GAIN = 1.0      # 명령 1.0 일 때 속도(m/s). 11/27 실제 배: 명령 0.70 -> 1.83 m/s = 약 2.6 (시험은 1.0 기준)
    PIVOT_EFF = 1.0   # 전진 0 제자리 회전 때 회전율 배율. 11/28 실제 로그: 전진 0 = 6.7도/초, 전진 0.15~0.3 = 17.6도/초 -> 실제 약 0.4
    YAW_GAIN = 1.2    # 회전 명령 1.0 일 때 회전율(rad/s). 11/27 실제 배 로그: 0.45 -> 0.2~0.28 rad/s = 약 0.5

    def camera(self):
        """camera/detections 모의: 낮은 튜브마다 화면 안 부분의 양 끝 각도 + 가운데 깊이. 각도 왼쪽 +."""
        cx, cy = self.x + self.CAM_FWD * math.sin(self.psi), self.y + self.CAM_FWD * math.cos(self.psi)
        dets = []
        for seg in self.low:
            seen = []
            for ox, oy, r in _boom(*seg):
                d = math.hypot(ox - cx, oy - cy) - r
                a = -wrap(math.atan2(ox - cx, oy - cy) - self.psi)
                if self.CAM_MIN < d < self.CAM_MAX and abs(a) <= math.radians(self.CAM_HALF_DEG):
                    seen.append((a, d))
            if len(seen) < 2:
                continue
            seen.sort()
            mid = seen[len(seen) // 2]
            dist = mid[1] * (1.0 + (self.rnd.gauss(0, 0.03) if self.noise else 0.0))
            dets.append({'color': 'R', 'kind': 'wall', 'angle': round(mid[0], 4),
                         'angle_left': round(seen[-1][0], 4), 'angle_right': round(seen[0][0], 4),
                         'distance': round(dist, 3), 'zone': 'center', 'is_target': False,
                         'shape': 'blob', 'area': 5000})
        return dets

    def hull_pts(self, x, y, psi):
        return [(x + a * math.sin(psi), y + a * math.cos(psi), r) for a, r in HULL]

    def clearance(self, x, y, psi):
        """선체 = 매끈한 캡슐 (축 길이 0.7 m + 반경 0.3 = 1.0 x 0.6 m).
        2026-11-26: 원 3개를 이어 붙인 모델은 원 사이 '오목한 홈'에 부표가 끼어 실제보다 빠지지 않았음 -> 캡슐로 교체."""
        s, c = math.sin(psi), math.cos(psi)
        bx, by = x + HULL_HALF * s, y + HULL_HALF * c
        sx, sy = x - HULL_HALF * s, y - HULL_HALF * c
        best = 99.0
        for ox, oy, r in self.circles():
            best = min(best, seg_dist(ox, oy, sx, sy, bx, by) - r - HULL_R)
        for w in self.walls:
            for k in range(9):                         # 벽은 선체 축 위 9점으로 근사
                u = k / 8.0
                best = min(best, seg_dist(sx + (bx - sx) * u, sy + (by - sy) * u, *w) - HULL_R)
        return best

    def scan(self):
        lx, ly = self.x + LIDAR_FWD * math.sin(self.psi), self.y + LIDAR_FWD * math.cos(self.psi)
        circ = self.lidar_circles()
        angles, ranges = [], []
        for i in range(360):
            a = math.radians(i - 180)               # 배 기준, 왼쪽 +
            h = self.psi - a
            dx, dy = math.sin(h), math.cos(h)
            best = 0.0
            for ox, oy, r in circ:
                fx, fy = ox - lx, oy - ly
                along = fx * dx + fy * dy
                if along <= 0:
                    continue
                perp2 = fx * fx + fy * fy - along * along
                if perp2 > r * r:
                    continue
                d = along - math.sqrt(r * r - perp2)
                if d > 0 and (best == 0.0 or d < best):
                    best = d
            for x1, y1, x2, y2 in self.walls:
                ex, ey = x2 - x1, y2 - y1
                den = dx * ey - dy * ex
                if abs(den) < 1e-9:
                    continue
                qx, qy = x1 - lx, y1 - ly
                tr = (qx * ey - qy * ex) / den
                u = (qx * dy - qy * dx) / den
                if tr > 0 and 0 <= u <= 1 and (best == 0.0 or tr < best):
                    best = tr
            angles.append(a)
            ranges.append(best if SCAN_MIN <= best < 25.0 else 0.0)
        return angles, ranges

    # ---------- 진행 ----------
    def sense(self):
        if self.gps_on:
            if self.noise:
                g = self.rnd.gauss
                self.brain.set_gps(self.t, *to_ll(self.x + g(0, 0.03), self.y + g(0, 0.03)),
                                   wrap(self.psi + g(0, math.radians(0.3))), max(0.0, abs(self.v) + g(0, 0.02)))
            else:
                self.brain.set_gps(self.t, *to_ll(self.x, self.y), self.psi, abs(self.v))
        self.last_scan = self.scan()
        self.brain.set_scan(self.t, *self.last_scan)
        if self.cam:
            self.brain.set_dets(self.t, self.camera())

    def tick(self):
        self.sense()
        fwd, turn, info = self.brain.step(self.t)
        self.hist.append((self.t, fwd, turn, self.v, self.x, self.y, info))
        for m in self.movers:
            m.step(DT)
        self.v += (fwd * self.V_GAIN - self.v) * DT / 1.0
        piv = self.PIVOT_EFF + (1.0 - self.PIVOT_EFF) * min(1.0, abs(fwd) / 0.15)   # 전진 0 이면 회전이 PIVOT_EFF 배
        npsi = wrap(self.psi - turn * self.YAW_GAIN * piv * DT)      # angular.z + = 좌회전 = 방위 감소
        nx = self.x + self.v * math.sin(npsi) * DT
        ny = self.y + self.v * math.cos(npsi) * DT
        if self.clearance(nx, ny, npsi) < 0:
            # 부딪힘: 실제 선체는 부표에 눌려도 '미끄러지듯' 일부 움직임은 됨.
            # 회전+이동이 안 되면 -> 이동만 -> 회전만 순서로 되는 만큼만 허용 (2026-11-26: 전부 취소하면 실제보다 훨씬 잘 끼임)
            tx = self.x + self.v * math.sin(self.psi) * DT
            ty = self.y + self.v * math.cos(self.psi) * DT
            if self.clearance(tx, ty, self.psi) >= 0:
                self.x, self.y = tx, ty
                self.v *= 0.5                          # 스치며 감속
            elif self.clearance(self.x, self.y, npsi) >= 0:
                self.psi = npsi
                self.v = 0.0
            else:
                self.v = 0.0
        else:
            self.x, self.y, self.psi = nx, ny, npsi
        c = self.clearance(self.x, self.y, self.psi)
        self.min_clear = min(self.min_clear, c)
        for hx, hy, hr in self.hull_pts(self.x, self.y, self.psi):
            for m in self.movers:
                self.min_clear_mover = min(self.min_clear_mover, math.hypot(m.x - hx, m.y - hy) - m.r - hr)
        if c <= CONTACT_GAP:
            if self.contact == 0.0:
                self.contact_events += 1
            self.contact += DT
            self.contact_max = max(self.contact_max, self.contact)
        else:
            self.contact = 0.0
        self.t += DT
        return fwd, turn, info

    def go(self):
        self.sense()
        self.brain.request_go(self.t)

    def run(self, sec, until_done=True):
        for _ in range(int(sec / DT)):
            self.tick()
            if until_done and self.brain.done_t is not None:
                break

    def result(self):
        b = self.brain
        return {
            'done': b.done_t is not None,
            'time': round(b.done_t - b.t_go, 1) if b.done_t is not None else None,
            'legs': len(b.leg_log),
            'contact_events': self.contact_events,
            'contact_max': round(self.contact_max, 1),
            'dq_10s': self.contact_max >= 10.0,
            'min_clear': round(self.min_clear, 2),
            'boat_clear': round(self.min_clear_mover, 2) if self.movers else None,
        }


# ======================= 시나리오 =======================
def _canal(x0, x1, y0, y1):
    return [(x0, y0, x0, y1), (x1, y0, x1, y1)]


SCENARIOS = {
    'slalom': dict(
        desc='부표 3개 지그재그 (기본)',
        wps=[(0, 30)], obstacles=[(0.3, 10, 0.3), (-1.2, 16, 0.3), (1.0, 21, 0.3)]),
    'buoy_on_line': dict(
        desc='진행선 정중앙에 부표 + 바로 옆 부표 (좁은 덩어리)',
        wps=[(0, 25)], obstacles=[(0.0, 10, 0.35), (0.9, 10.3, 0.3), (-0.9, 10.3, 0.3)]),
    'narrow_gap': dict(
        desc='가로로 늘어선 부표줄, 틈 0.8 m (통과 불가 폭) - 밀고 들어가는 상황',
        wps=[(0, 25)], obstacles=[(x * 1.4, 12, 0.3) for x in range(-2, 3)]),
    'tight_gap_ok': dict(
        desc='가로 부표줄에 통과 가능한 틈 하나 (부표 사이 1.3 m) - 조심해서 통과해야 함',
        wps=[(0, 25)], obstacles=[(-3.2, 12, 0.3), (-1.6, 12, 0.3), (1.6, 12, 0.3), (3.2, 12, 0.3)]),
    'opponent_slow': dict(
        desc='토너먼트: 상대 보트가 진행선 위에서 느리게(0.3 m/s) 앞서 감 - 추월',
        wps=[(0, 35)], movers=[dict(path=[(0.2, 6), (0.2, 40)], speed=0.3, r=0.55)]),
    'canal_corner': dict(
        desc='수로 벽(폭 7 m) + 코너 + 벽 쪽 부표',
        wps=[(0, 20), (12, 26)], walls=_canal(-3.5, 3.5, -2, 22) + [(-3.5, 22, 8, 30), (3.5, 22, 14, 22)],
        obstacles=[(2.6, 12, 0.3), (-1.0, 17, 0.3)]),
    'opponent_stall': dict(
        desc='토너먼트: 앞서 가던 상대 보트가 진행선 위에서 멈춤',
        wps=[(0, 30)], movers=[dict(path=[(0.3, 4), (0.3, 13)], speed=0.5, r=0.55)]),
    'opponent_cross_late': dict(
        desc='토너먼트: 상대 보트가 앞을 늦게 가로지름 - 최대 출력이면 먼저 통과 가능',
        wps=[(0, 30)], movers=[dict(path=[(-9, 17), (9, 17)], speed=0.6, r=0.55, delay=8.0)]),
    'opponent_ahead': dict(
        desc='토너먼트: 상대 보트가 0.7 m/s 로 앞서 감 - 계산상 앞지를 수 있음 -> 옆 차선으로 최대 출력 추월',
        wps=[(0, 40)], movers=[dict(path=[(0.2, 4), (0.2, 60)], speed=0.7, r=0.55)]),
    'opponent_fast': dict(
        desc='토너먼트: 상대 보트가 0.8 m/s 로 앞서 감 - 남은 거리로는 못 앞지름 -> 간격 두고 따라가기',
        wps=[(0, 40)], movers=[dict(path=[(0.2, 4), (0.2, 60)], speed=0.8, r=0.55)]),
    'opponent_cross': dict(
        desc='토너먼트: 상대 보트가 옆에서 가로질러 옴',
        wps=[(0, 30)], movers=[dict(path=[(-8, 14), (8, 10)], speed=0.6, r=0.55, delay=4.0)]),
}


def random_field(seed, dense):
    """비교용 랜덤 부표밭 (sim 비교 스크립트와 같은 생성식). dense = 10~14개, 최소 간격 1.0 m."""
    import random
    rnd = random.Random(seed * 7 + dense)
    n, sep = (rnd.randint(10, 14), 1.0) if dense else (rnd.randint(7, 11), 1.25)
    obs, tries = [], 0
    while len(obs) < n and tries < 5000:
        tries += 1
        x, y = rnd.uniform(-2.6, 2.6), rnd.uniform(6, 26)
        if all(math.hypot(x - o[0], y - o[1]) > sep for o in obs):
            obs.append((x, y, 0.3))
    return obs


def _boom(x1, y1, x2, y2, r=0.18):
    """누운 주황 원통 부표(붐) = 가는 원을 이어 붙임. 대회장 사진(11/27): 길이 약 1.5~2 m, 지름 약 0.35 m."""
    n = max(2, int(math.hypot(x2 - x1, y2 - y1) / 0.25) + 1)
    return [(x1 + (x2 - x1) * k / (n - 1), y1 + (y2 - y1) * k / (n - 1), r) for k in range(n)]


def _rope(x1, y1, x2, y2, step=0.6, r=0.1):
    """노란 공 줄 (통로 경계). 공 지름 약 0.2 m, 간격 약 0.6 m."""
    n = max(2, int(math.hypot(x2 - x1, y2 - y1) / step) + 1)
    return [(x1 + (x2 - x1) * k / (n - 1), y1 + (y2 - y1) * k / (n - 1), r) for k in range(n)]


# 북항 대회장 사진(2026-11-27) 기반 추정 배치: 파란 폰툰 출발 -> 노란 공 줄 통로(폭 약 8 m) 안에
# 세운 주황 원통(지름 0.35) 과 누운 주황 붐(1.8 m)이 엇갈려 있음. 실제 치수·배치는 연습 때 재서 고칠 것.
_VENUE = (_rope(-4.0, 6, -4.0, 36) + _rope(4.0, 6, 4.0, 36)
          + [(0.5, 9.5, 0.2)]                       # 입구 세운 부표
          + _boom(-4.0, 13.5, -2.0, 13.8)          # 왼쪽 줄에서 튀어나온 붐
          + _boom(1.0, 17.0, 2.8, 17.6)            # 오른쪽 붐
          + [(-1.3, 21.0, 0.2)]                     # 가운데 세운 부표
          + _boom(-2.6, 25.5, -0.8, 25.2)          # 끝쪽 붐 덩어리 (사진 안쪽)
          + _boom(0.6, 27.5, 2.4, 27.5)
          + _boom(-0.4, 30.0, 1.4, 30.3)
          + [(3.0, 31.5, 0.2), (-3.2, 29.0, 0.2)])
SCENARIOS['venue'] = dict(
    desc='북항 대회장 추정 배치 (11/27 사진): 노란 공 줄 통로 + 세운 원통 + 누운 붐',
    wps=[(0, 18), (0, 38)], obstacles=_VENUE)
SCENARIOS['venue_duel'] = dict(
    desc='북항 추정 배치 + 토너먼트: 옆 출발 상대 보트 0.65 m/s 가 같은 통로를 감',
    wps=[(0, 18), (0, 38)], obstacles=_VENUE,
    movers=[dict(path=[(2.0, 1), (2.0, 8), (2.2, 12), (-0.2, 15.5), (-0.2, 19), (2.2, 22.5), (-0.4, 28.5),
                       (0.0, 40)], speed=0.65, r=0.55)])

# 11/27 16:24 연습 재현: 진행선 바로 옆(왼쪽 앞)에 납작한 튜브. 라이다로는 안 보임
SCENARIOS['low_tube'] = dict(
    desc='연습 재현: 진행선 위 물에 납작하게 뜬 주황 튜브 2 m (라이다 X, 카메라만 봄)',
    wps=[(0, 30)], obstacles=[], low=[(-1.4, 13.0, 0.5, 13.6)])
# 대회장 추정 배치에서 누운 붐을 전부 '납작한 튜브'로 (라이다엔 세운 원통·공 줄만 보임)
_VENUE_STAND = [o for o in _VENUE if o[2] != 0.18]
_VENUE_LOW = [(-4.0, 13.5, -2.0, 13.8), (1.0, 17.0, 2.8, 17.6), (-2.6, 25.5, -0.8, 25.2),
              (0.6, 27.5, 2.4, 27.5), (-0.4, 30.0, 1.4, 30.3)]
SCENARIOS['venue_low'] = dict(
    desc='북항 추정 배치, 누운 붐 = 라이다에 안 보이는 납작한 튜브 (카메라만 봄)',
    wps=[(0, 18), (0, 38)], obstacles=_VENUE_STAND, low=_VENUE_LOW)

# ======================= 북항 실측 코스 (11/27 16:24 연습 로그 기준) =======================
# 좌표 = 연습 출발 자리(35.112908, 129.048808) 기준 동(x)/북(y) m. 중간점 P1 / 최종점 P2 / 3번 점 P3 은 mark_wp 로 찍은 실제 점.
# 배 운동 = 실제 배 로그 값 (명령 1.0 -> 2.6 m/s, 회전 1.0 -> 0.5 rad/s). 실제 배는 시뮬 기본보다 2.6배 빠르고 2.4배 덜 돎
# -> 회전 반경이 약 6배 (최대 회전으로도 반경 약 6~7 m). 늦게 본 물체는 못 피함.
REAL_DYN = (2.6, 0.5)
REAL_PIVOT = 0.4       # 실제 배: 전진 0 제자리 회전은 전진 줄 때의 약 40% 만 돎 (11/28 로그 6.7 vs 17.6도/초)
BH_START = (0.8, -2.2, math.radians(333.0))            # 출발 자세: 폰툰 앞, 선수 333도 (첫 점 방향 296도와 37도 어긋남)
BH_P1, BH_P2, BH_P3 = (-27.39, 12.85), (-74.53, 36.26), (0.74, -2.65)


def _bh_leg2(along, side):
    """P1->P2 진행선 기준 (앞 along m, 옆 side m: + 가 왼쪽) -> x, y."""
    L = math.hypot(BH_P2[0] - BH_P1[0], BH_P2[1] - BH_P1[1])
    ux, uy = (BH_P2[0] - BH_P1[0]) / L, (BH_P2[1] - BH_P1[1]) / L
    return BH_P1[0] + ux * along - uy * side, BH_P1[1] + uy * along + ux * side


# 튜브 A (실측): +27초 접촉. 배 위치·선수각·속도 급감(1.81 -> 1.30)·배 카메라 '왼쪽 앞을 가득' 에서 역산.
#   진행선 왼쪽 0.4 m 부터 왼쪽으로 2 m, 물에 납작 (라이다 X, 카메라 O)
_BH_TUBE_A = (*_bh_leg2(10.4, -0.4), *_bh_leg2(10.4, -2.4))
# 튜브 B (추정): +35초 '추월 #174'(가짜 배, 진행선 오른쪽 약 2.6 m) + +36초 배 카메라 정면 튜브 + +37초 왼쪽 회피
_BH_TUBE_B = (*_bh_leg2(20.0, 1.2), *_bh_leg2(21.8, 1.6))
SCENARIOS['bukhang_1127'] = dict(
    desc='북항 실측: 11/27 연습 재현 (실제 P1·P2, 실제 배 속도·회전, 박았던 납작 튜브 A + 추정 튜브 B)',
    wps=[BH_P1, BH_P2], start=BH_START, dyn=REAL_DYN, low=[_BH_TUBE_A, _BH_TUBE_B])
SCENARIOS['bukhang_u'] = dict(
    desc='북항 실측: P1 -> P2 -> P3 (P2 에서 179도 U턴해 폰툰 쪽으로 복귀), 튜브 A·B, 실제 배 운동',
    wps=[BH_P1, BH_P2, BH_P3], start=BH_START, dyn=REAL_DYN, low=[_BH_TUBE_A, _BH_TUBE_B])
# 사진 추정 배치(_VENUE: 노란 공 줄 통로 + 세운 원통 + 누운 붐)를 실제 2구간(P1->P2) 위에 얹음. 붐은 전부 납작(최악)
_BH_ROT = [(*_bh_leg2(y - 6.0, x), r) for x, y, r in _VENUE_STAND]
_BH_ROT_LOW = [(*_bh_leg2(y1 - 6.0, x1), *_bh_leg2(y2 - 6.0, x2)) for x1, y1, x2, y2 in _VENUE_LOW]
SCENARIOS['bukhang_photo'] = dict(
    desc='북항 실측 코스 + 사진 추정 장애물(공 줄 통로·세운 원통·납작 붐 5개)을 2구간에 배치, 실제 배 운동',
    wps=[BH_P1, BH_P2], start=BH_START, dyn=REAL_DYN, obstacles=_BH_ROT, low=_BH_ROT_LOW)
SCENARIOS['bukhang_duel'] = dict(
    desc='북항 실측 + 토너먼트: 오른쪽 옆 폰툰에서 같이 출발한 상대 배 1.5 m/s 가 같은 코스로 감, 튜브 A·B',
    wps=[BH_P1, BH_P2], start=BH_START, dyn=REAL_DYN, low=[_BH_TUBE_A, _BH_TUBE_B],
    movers=[dict(path=[(3.0, -1.5), (1.0, 3.0), BH_P1, _bh_leg2(15.0, 1.5), BH_P2], speed=1.5, r=0.55, delay=0.5)])

SCENARIOS['bukhang_photo_fast'] = dict(
    desc='북항 실측 + 사진 추정 장애물 + 토너먼트: 오른쪽 옆에서 같이 출발한 상대 배가 우리보다 빠름(2.2 m/s, 우리 약 1.8)',
    wps=[BH_P1, BH_P2], start=BH_START, dyn=REAL_DYN, obstacles=_BH_ROT, low=_BH_ROT_LOW,
    movers=[dict(path=[(3.0, -1.5), (1.0, 3.0), _bh_leg2(-1.0, 1.5), _bh_leg2(4.0, 2.2), _bh_leg2(10.0, 2.5),
                       _bh_leg2(17.0, -1.2), _bh_leg2(24.0, 1.8), _bh_leg2(30.0, 0.5), BH_P2], speed=2.2, r=0.55, delay=0.5)])

# 11/28 예선 1차 로그(카메라 발견 64개 -> 2 m 안끼리 묶음 25개)로 추정한 실제 튜브 밭. (구간2 앞 m, 오른쪽 + m)
# 방향은 모름 -> 0.9 m 튜브를 번갈아 진행방향/가로로. 물에 납작 = 라이다 X 가정 (비관적)
_Q1_TUBES = [(5.5, 0.2), (8.2, 2.3), (6.3, -5.2), (3.0, -0.4), (5.3, -3.0), (8.8, -7.3), (11.1, -0.4), (13.3, 3.3),
             (9.4, -3.9), (13.1, 0.1), (8.9, 6.0), (14.8, -1.6), (8.2, -0.7), (14.8, 3.2), (12.4, 6.2), (18.3, -1.5),
             (20.3, -3.4), (23.5, -2.6), (16.9, 2.5), (14.8, 6.0), (17.8, 6.2), (22.7, 1.4), (19.6, 1.4), (21.8, -5.2),
             (26.2, -3.7)]
_Q1_LOW = []
for _k, (_a, _s) in enumerate(_Q1_TUBES):
    if _k % 2:
        _Q1_LOW.append((*_bh_leg2(_a - 0.45, -_s), *_bh_leg2(_a + 0.45, -_s)))     # _bh_leg2 의 side 는 왼쪽 +
    else:
        _Q1_LOW.append((*_bh_leg2(_a, -_s - 0.45), *_bh_leg2(_a, -_s + 0.45)))
SCENARIOS['bukhang_q1'] = dict(
    desc='북항 예선 1차 재현: 로그로 추정한 실제 튜브 밭 25개 (구간2 앞 3~26 m, 통로 전체 폭), 실제 배 운동',
    wps=[BH_P1, BH_P2], start=BH_START, dyn=REAL_DYN, low=_Q1_LOW)

# 11/28 예선 2차 로그 카메라 탐지(48개 -> 23개)로 추정한 튜브. 2차는 앞 31~37 m 에서 가운데로 가다 부표에 박고 멈춤 (오른쪽은 뚫림)
_Q2_TUBES = [(3.6, -1.3), (6.8, 1.1), (8.6, -3.6), (8.9, 4.2), (9.2, -5.6), (9.3, 0.9), (12.0, -1.4), (13.8, -0.2), (14.7, -2.3),
             (16.4, -0.3), (17.9, 2.8), (18.3, -1.2), (21.8, -1.1), (25.8, -1.2), (28.6, -3.8), (28.7, -1.8), (30.8, -0.9),
             (31.8, 1.1), (31.9, -4.0), (33.4, -1.7), (34.1, -6.2), (34.9, 2.3), (35.8, -0.9)]
_Q2_LOW = []
for _k, (_a, _s) in enumerate(_Q2_TUBES):
    if _k % 2:
        _Q2_LOW.append((*_bh_leg2(_a - 0.45, -_s), *_bh_leg2(_a + 0.45, -_s)))
    else:
        _Q2_LOW.append((*_bh_leg2(_a, -_s - 0.45), *_bh_leg2(_a, -_s + 0.45)))
SCENARIOS['bukhang_q2'] = dict(
    desc='북항 예선 2차 재현: 로그로 추정한 튜브 23개 (구간2 앞 3~36 m, 끝쪽 31~36 m 가운데 막힘), 실제 배 운동',
    wps=[BH_P1, BH_P2], start=BH_START, dyn=REAL_DYN, low=_Q2_LOW)

SCENARIOS['dense_field'] = dict(
    desc='촘촘한 랜덤 부표밭 (rd:20) - 부표 14개, 가운데 3 x 3 m 에 6개 몰림',
    wps=[(0, 32)], obstacles=random_field(20, True))


def make_sim(name, log=None, seed=1):
    sc = SCENARIOS[name]
    movers = [Mover(**m) for m in sc.get('movers', [])]
    x, y, psi = sc.get('start', (0.0, 0.0, 0.0))
    s = Sim(sc['wps'], obstacles=sc.get('obstacles', ()), walls=sc.get('walls', ()), movers=movers, log=log,
            seed=seed, low=sc.get('low', ()), x=x, y=y, psi=psi)
    if sc.get('dyn'):
        s.V_GAIN, s.YAW_GAIN = sc['dyn']      # 실측 코스 = 실제 배 운동
        s.PIVOT_EFF = REAL_PIVOT
    return s


if __name__ == '__main__':
    for name in SCENARIOS:
        s = make_sim(name)
        s.go()
        s.run(150.0)
        print(f'{name:<15} {s.result()}')
