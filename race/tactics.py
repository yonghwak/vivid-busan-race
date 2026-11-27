#!/usr/bin/env python3
"""
라이다 물체 추적 - '부표(정지)' 와 '상대 배(움직임)' 구분.

원리 (사용자 아이디어를 좌표로 바꾼 것):
  라이다가 보는 건 '상대 위치' = 물체 위치 - 내 위치. 부표는 다가오는 속도가 '내 속도'와 같고,
  움직이는 배는 '내 속도 + 그 배 속도'로 다가온다. 그래서 라이다 점을 GPS/INS 로 '절대 좌표'로 옮긴 뒤
  시간에 따른 위치 변화를 보면 내 속도가 빠지고 물체 자신의 속도만 남는다.
    -> 절대 속도 ~ 0  : 부표/벽 (정지 물체)
    -> 절대 속도 > 0.3 m/s 가 0.6초 이상 : 배 (한 번 배로 판정되면 멈춰도 배로 기억)
  폭(크기)은 판정에 안 씀: 붙은 부표 여러 개·벽 조각이 넓게 보여 배로 오판됨 (시뮬 확인). 기록만 함.

주의 (현장 확인):
  - INS 선수각이 회전 중에 늦게 따라오면, 정지 부표가 '옆으로 움직이는 것'처럼 보일 수 있다 (거리 x 각속도 오차).
    -> 회전이 빠를 때(> 25 도/초)는 '움직임' 판정을 보류한다.
  - GPS 튐도 가짜 속도를 만든다 -> 1.2초 창 회귀로 평균.
"""
import math

R_EARTH = 6371000.0


class Track:
    __slots__ = ('id', 'x', 'y', 'vx', 'vy', 'hist', 'last_t', 'first_t', 'width', 'width_max',
                 'move_t', 'moved', 'n', 'trail')

    def __init__(self, tid, t, x, y, w):
        self.id, self.x, self.y, self.vx, self.vy = tid, x, y, 0.0, 0.0
        self.hist = [(t, x, y)]
        self.last_t = self.first_t = t
        self.width = self.width_max = w
        self.move_t = None          # 빠르게 움직이기 시작한 시각
        self.moved = False          # 한 번이라도 '배'로 판정됐는지 (멈춰도 유지)
        self.n = 1
        self.trail = [(t, x, y)]    # 지나간 자리 (TRAIL_SEC). 배로 판정되면 이 자리에 찍힌 라이다 점을 지도에서 지움

    @property
    def speed(self):
        return math.hypot(self.vx, self.vy)


class Tracker:
    CLUSTER_GAP = 0.5        # 이웃 점 사이가 이보다 멀면 다른 물체
    MAX_R = 20.0             # 이 거리까지만 추적 (RPLIDAR S3 최대 40 m, 물 위 반사 고려해 20 m)
    WALL_W = 3.0             # 이보다 넓은 덩어리는 벽/폰툰 -> 추적 안 함
    GATE = 0.8               # 예측 위치에서 이 거리 안이면 같은 물체
    WIN = 2.0                # 속도 계산 창(초)
    MOVE_V = 0.30            # 이보다 빠르면 '움직임'
    MOVE_HOLD = 1.0          # 이 시간 이상 계속 움직여야 '배'로 확정 (0.6 -> 1.0: 다른 부표에 일부 가려진 부표가 0.36 m/s 로 오판, 11/26)
    BOAT_W = 0.9             # (안 씀) 보이는 폭이 이 이상이면 배
    BOAT_MIN_W = 0.3         # 한 번도 이만큼 넓게 보인 적 없으면 배 아님 (노란 공 줄의 공 하나 0.2 m)
    YAW_HOLD = math.radians(25)   # 이보다 빨리 돌고 있으면 움직임 판정 보류
    KEEP = 1.0               # 안 보이면 지우는 시간 (배는 3초)
    KEEP_BOAT = 3.0

    def __init__(self):
        self.lat0 = self.lon0 = None
        self.tracks = []
        self.next_id = 1
        self.prev_psi = None
        self.prev_t = None
        self.yaw_rate = 0.0

    # ---------- 좌표 ----------
    def to_xy(self, lat, lon):
        if self.lat0 is None:
            self.lat0, self.lon0 = lat, lon
        k = math.pi / 180.0 * R_EARTH
        return (lon - self.lon0) * k * math.cos(math.radians(self.lat0)), (lat - self.lat0) * k

    def to_ll(self, x, y):
        k = math.pi / 180.0 * R_EARTH
        return self.lat0 + y / k, self.lon0 + x / (k * math.cos(math.radians(self.lat0)))

    # ---------- 갱신 ----------
    def update(self, t, lat, lon, psi, angles, ranges):
        x0, y0 = self.to_xy(lat, lon)
        if self.prev_psi is not None and t > self.prev_t:
            d = math.atan2(math.sin(psi - self.prev_psi), math.cos(psi - self.prev_psi))
            self.yaw_rate = 0.7 * self.yaw_rate + 0.3 * abs(d) / (t - self.prev_t)
        self.prev_psi, self.prev_t = psi, t
        s, c = math.sin(psi), math.cos(psi)
        pts = []
        for a, r in zip(angles, ranges):
            if 0.05 < r < self.MAX_R:
                bx, by = r * math.cos(a), r * math.sin(a)          # 앞, 왼쪽
                pts.append((a, x0 + bx * s - by * c, y0 + bx * c + by * s))
        pts.sort()
        clusters, cur = [], []
        for p in pts:
            if cur and math.hypot(p[1] - cur[-1][1], p[2] - cur[-1][2]) > self.CLUSTER_GAP:
                clusters.append(cur)
                cur = []
            cur.append(p)
        if cur:
            if clusters and math.hypot(cur[-1][1] - clusters[0][0][1], cur[-1][2] - clusters[0][0][2]) <= self.CLUSTER_GAP:
                clusters[0] = cur + clusters[0]                      # -180/+180 경계에서 끊긴 덩어리 잇기
            else:
                clusters.append(cur)
        meas = []

        def dist_of(cl):
            return min(math.hypot(p[1] - x0, p[2] - y0) for p in cl)
        for i, cl in enumerate(clusters):
            if len(cl) < 2:
                continue
            w = math.hypot(cl[-1][1] - cl[0][1], cl[-1][2] - cl[0][2])
            if w > self.WALL_W:
                continue
            cx = sum(p[1] for p in cl) / len(cl)
            cy = sum(p[2] for p in cl) / len(cl)
            # 가림 판정: 덩어리 양 끝 바로 옆(각도 3도 안)에 '더 가까운' 다른 물체가 있으면 일부가 가려진 것
            # -> 보이는 부분이 바뀌며 중심이 미끄러져 가짜 속도가 생김 (2026-11-26 시뮬: 가려진 부표 0.39 m/s 오판)
            d_me = dist_of(cl)
            occl = False
            for j in (i - 1, (i + 1) % len(clusters)):
                if j == i or not (0 <= j < len(clusters)):
                    continue
                other = clusters[j]
                if dist_of(other) < d_me - 0.3:
                    gap = min(abs(math.atan2(math.sin(cl[0][0] - other[-1][0]), math.cos(cl[0][0] - other[-1][0]))),
                              abs(math.atan2(math.sin(cl[-1][0] - other[0][0]), math.cos(cl[-1][0] - other[0][0]))))
                    if gap < math.radians(3):
                        occl = True
            meas.append([cx, cy, w, occl])
        # ---- 연결 (가까운 것부터) ----
        pairs = []
        for ti, tr in enumerate(self.tracks):
            dt = t - tr.last_t
            px, py = tr.x + tr.vx * dt, tr.y + tr.vy * dt
            gate = self.GATE + tr.speed * dt
            for mi, m in enumerate(meas):
                d = math.hypot(m[0] - px, m[1] - py)
                if d < gate:
                    pairs.append((d, ti, mi))
        pairs.sort()
        used_t, used_m = set(), set()
        for d, ti, mi in pairs:
            if ti in used_t or mi in used_m:
                continue
            used_t.add(ti)
            used_m.add(mi)
            self._update_track(self.tracks[ti], t, meas[mi])
        for mi, m in enumerate(meas):
            if mi not in used_m:
                self.tracks.append(Track(self.next_id, t, m[0], m[1], m[2]))
                self.next_id += 1
        self.tracks = [tr for tr in self.tracks
                       if t - tr.last_t < (self.KEEP_BOAT if self.is_boat(tr) else self.KEEP)]

    MOVE_NET = 0.5           # 창(2초) 안에서 실제로 이만큼 이상 옮겨가야 '움직임' (중심점 흔들림·가림 제외)
    TRAIL_SEC = 20.0         # 지나간 자리 기억 (조심 모드 지도 기억 15초보다 길게)
    WIDTH_JUMP = 0.25        # 보이는 폭이 한 번에 이만큼 넘게 변하면 = 덩어리 구성이 바뀜 -> 속도 기록 새로 시작

    def _update_track(self, tr, t, m):
        if abs(m[2] - tr.width) > self.WIDTH_JUMP:
            tr.hist = []                                   # 붙은 부표 여러 개가 합쳐졌다 갈라지면 중심이 튀어 가짜 속도가 생김
            tr.vx = tr.vy = 0.0
            tr.move_t = None
        tr.x, tr.y = m[0], m[1]
        tr.width = m[2]
        tr.width_max = max(tr.width_max, m[2]) if tr.n > 3 else m[2]
        tr.n += 1
        tr.last_t = t
        tr.hist.append((t, m[0], m[1]))
        if math.hypot(m[0] - tr.trail[-1][1], m[1] - tr.trail[-1][2]) > 0.3:
            tr.trail.append((t, m[0], m[1]))
        while len(tr.trail) > 1 and t - tr.trail[0][0] > self.TRAIL_SEC:
            tr.trail.pop(0)
        while tr.hist and t - tr.hist[0][0] > self.WIN:
            tr.hist.pop(0)
        if len(tr.hist) >= 4 and tr.hist[-1][0] - tr.hist[0][0] >= 0.5:
            ts = [h[0] for h in tr.hist]
            tm = sum(ts) / len(ts)
            den = sum((x - tm) ** 2 for x in ts) or 1e-9
            tr.vx = sum((h[0] - tm) * h[1] for h in tr.hist) / den
            tr.vy = sum((h[0] - tm) * h[2] for h in tr.hist) / den
        net = math.hypot(tr.hist[-1][1] - tr.hist[0][1], tr.hist[-1][2] - tr.hist[0][2]) if len(tr.hist) > 1 else 0.0
        if m[3]:                                           # 가려진 상태에선 움직임 판정 안 함 (기록도 새로)
            tr.move_t = None
            tr.hist = tr.hist[-1:]
        elif tr.speed > self.MOVE_V and net >= self.MOVE_NET and self.yaw_rate < self.YAW_HOLD:
            if tr.move_t is None:
                tr.move_t = t
            if t - tr.move_t >= self.MOVE_HOLD and m[2] >= self.BOAT_MIN_W:
                tr.moved = True                            # 움직임을 확정하는 순간에도 폭 확인 (공 하나가 움직인 뒤 옆 공과 합쳐져 넓어지는 경우 제외)
        else:
            tr.move_t = None

    # ---------- 질의 ----------
    def is_boat(self, tr):
        # '크면 배' 기준(width_max >= BOAT_W)은 쓰지 않음: 붙어 있는 부표 3개, 벽 조각이 배로 오판됨 (2026-11-26 시뮬).
        # 토너먼트는 동시 출발이라 상대 배는 반드시 한 번 움직이는 게 보인다 -> 움직임으로 판정.
        # 단 '작으면 배 아님'(BOAT_MIN_W)은 씀: 노란 공 줄(0.6 m 간격)은 지나가며 옆 공으로 추적이 옮겨붙어
        # 공 하나(폭 0.17 m)가 0.39 m/s 로 움직이는 것처럼 보임 (대회장 시뮬 11/27). 상대 배는 어느 방향이든 0.5 m 이상.
        return tr.moved and tr.width_max >= self.BOAT_MIN_W

    def boats(self):
        return [tr for tr in self.tracks if self.is_boat(tr)]
