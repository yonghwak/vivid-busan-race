#!/usr/bin/env python3
"""
race_run.py 주행 로직 테스트 - ROS 없이 맥/젯슨 어디서나:
    python3 -m unittest race/test_race_run.py -v
회피 엔진(올인원)은 reference/allinone_final.py 를 읽는다 (RACE_ALLINONE 으로 바꿀 수 있음).

배 모델은 아주 단순한 운동학 (실제 선체 응답 아님): 속도 = fwd x 1.0 m/s 로 1초 지연, 회전율 = turn x 1.2 rad/s.
라이다 = 원 장애물에 360개 광선. 테스트 목적은 '주행 로직의 판단 순서'이지 성능 수치가 아님.
"""
import math
import os
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import race_run as rr  # noqa: E402

ALLINONE = os.environ.get('RACE_ALLINONE', os.path.join(HERE, '..', 'reference', 'allinone_final.py'))
NS = rr.load_allinone(ALLINONE)
RaceBrain = rr.make_race_brain(NS)

LAT0, LON0 = 35.1000, 129.0400
M_LAT = 111320.0
M_LON = 111320.0 * math.cos(math.radians(LAT0))
DT = 0.1


def to_ll(x, y):
    """로컬 (x 동, y 북) m -> (위도, 경도)."""
    return LAT0 + y / M_LAT, LON0 + x / M_LON


class Sim:
    def __init__(self, wps_xy, obstacles=(), x=0.0, y=0.0, psi=0.0):
        self.x, self.y, self.psi, self.v = x, y, psi, 0.0
        self.obs = list(obstacles)                     # [(x, y, 반경)]
        self.logs = []
        self.brain = RaceBrain({}, {}, {}, ['avoid'], log=self.logs.append,
                               waypoints=[to_ll(*p) for p in wps_xy])
        self.t = 1000.0
        self.gps_on = True
        self.hist = []                                 # (t, fwd, turn, v, x, y, info)
        self.min_clear = 99.0

    def scan(self):
        angles, ranges = [], []
        for i in range(360):
            a = math.radians(i - 180)                  # 배 기준, 왼쪽 +
            h = self.psi - a                           # 절대 방위
            dx, dy = math.sin(h), math.cos(h)
            best = 0.0
            for ox, oy, r in self.obs:
                fx, fy = ox - self.x, oy - self.y
                along = fx * dx + fy * dy
                if along <= 0:
                    continue
                perp2 = fx * fx + fy * fy - along * along
                if perp2 > r * r:
                    continue
                d = along - math.sqrt(r * r - perp2)
                if d > 0 and (best == 0.0 or d < best):
                    best = d
            angles.append(a)
            ranges.append(best if 0.45 <= best < 25.0 else 0.0)   # scan_min_range 0.45 와 같게
        return angles, ranges

    def sense(self):
        if self.gps_on:
            self.brain.set_gps(self.t, *to_ll(self.x, self.y), self.psi, abs(self.v))
        self.brain.set_scan(self.t, *self.scan())

    def tick(self):
        self.sense()
        fwd, turn, info = self.brain.step(self.t)
        self.hist.append((self.t, fwd, turn, self.v, self.x, self.y, info))
        self.v += (fwd * 1.0 - self.v) * DT / 1.0
        self.psi = NS['wrap'](self.psi - turn * 1.2 * DT)   # angular.z + = 좌회전 = 방위 감소
        self.x += self.v * math.sin(self.psi) * DT
        self.y += self.v * math.cos(self.psi) * DT
        for ox, oy, r in self.obs:
            self.min_clear = min(self.min_clear, math.hypot(ox - self.x, oy - self.y) - r)
        self.t += DT
        return fwd, turn, info

    def run(self, sec, until_done=True):
        for _ in range(int(sec / DT)):
            self.tick()
            if until_done and self.brain.done_t is not None:
                break


class RaceRunTest(unittest.TestCase):
    def setUp(self):
        self.saved = {k: getattr(rr, k) for k in ('PRE_M', 'RACE_SPEED', 'GPS_COAST_SEC')}
        rr.RACE_SPEED = 0.85                      # 가속 로직 시험 (레이스 기본은 0.70 = 가속 없음, 11/28)

    def tearDown(self):
        for k, v in self.saved.items():
            setattr(rr, k, v)

    def test_no_output_before_go(self):
        s = Sim([(0, 30)])
        s.run(5.0, until_done=False)
        self.assertTrue(all(h[1] == 0.0 and h[2] == 0.0 for h in s.hist), '출발 전에 출력이 나감 (부정출발)')
        self.assertIn('출발 대기', s.hist[-1][6])

    def test_go_refused_without_waypoints(self):
        s = Sim([])
        s.sense()
        s.brain.request_go(s.t)
        self.assertFalse(s.brain.go)

    def test_open_course_completes_fast_without_stopping(self):
        s = Sim([(0, 25), (20, 25), (20, 50)])
        s.sense()
        s.brain.request_go(s.t)
        s.run(120.0)
        b = s.brain
        self.assertIsNotNone(b.done_t, '완주 못 함:\n' + '\n'.join(s.logs[-10:]))
        self.assertEqual([leg for leg, _ in b.leg_log], [0, 1, 2])
        fwds = [h[1] for h in s.hist]
        self.assertTrue(any(abs(f - rr.RACE_SPEED) < 1e-9 for f in fwds), '직선에서 가속이 한 번도 안 걸림')
        for leg, el in b.leg_log[:-1]:                  # 중간점 지날 때 멈추지 않음
            t_hit = b.t_go + el
            v = min(h[3] for h in s.hist if abs(h[0] - t_hit) < 0.5)
            self.assertGreater(v, 0.3, f'중간점 {leg + 1} 에서 거의 멈춤 (속도 {v:.2f})')
        print(f'\n  [열린 코스] 완주 {b.done_t - b.t_go:.1f}초, 구간 도달 {[round(e, 1) for _, e in b.leg_log]}')

    def test_turn_headroom_always_kept(self):
        s = Sim([(0, 25), (20, 25), (20, 50)], obstacles=[(0.5, 12, 0.4)])
        s.sense()
        s.brain.request_go(s.t)
        s.run(120.0)
        for t, fwd, turn, *_ in s.hist:
            self.assertLessEqual(fwd * 400 + abs(turn) * 200, 400 + 1e-6,
                                 f'PWM 포화로 회전이 잘림 (fwd {fwd}, turn {turn})')

    def test_no_boost_with_obstacle_ahead(self):
        rr.PRE_M = 0.0
        s = Sim([(0, 40)], obstacles=[(0, 4.0, 0.3)])
        s.sense()
        s.brain.request_go(s.t)
        for _ in range(5):
            fwd, turn, info = s.tick()
            self.assertLess(fwd, rr.RACE_SPEED, f'앞 4 m 장애물인데 가속: {info}')

    def test_no_boost_right_before_sharp_corner(self):
        rr.PRE_M = 0.0
        s = Sim([(0, 10), (10, 10)], y=7.5)             # 중간점 2.5 m 앞, 다음 구간 90도
        s.sense()
        s.brain.request_go(s.t)
        s.brain.leg_start = (LAT0, LON0)                # 첫 구간 = (0,0) -> (0,10)
        fwd, turn, info = s.tick()
        self.assertLess(fwd, rr.RACE_SPEED, info)
        self.assertIn('코너 앞', info)

    def test_gps_dropout_coasts_then_stops(self):
        s = Sim([(0, 60)])
        s.sense()
        s.brain.request_go(s.t)
        s.run(8.0, until_done=False)
        s.gps_on = False
        s.run(2.0, until_done=False)
        fwd, turn, info = s.hist[-1][1], s.hist[-1][2], s.hist[-1][6]
        self.assertGreater(fwd, 0.0, f'GPS 2초 끊김에 멈춤: {info}')
        self.assertEqual(turn, 0.0)
        s.run(2.5, until_done=False)
        self.assertEqual(s.hist[-1][1], 0.0, f'GPS {rr.GPS_COAST_SEC}초 넘게 끊겼는데 계속 감: {s.hist[-1][6]}')
        s.gps_on = True
        s.run(1.0, until_done=False)
        self.assertGreater(s.hist[-1][1], 0.0, 'GPS 복구 뒤 다시 안 감')

    def test_pass_line_counts_as_reached(self):
        rr.PRE_M = 0.0
        s = Sim([(0, 10), (0, 30)])
        s.sense()
        s.brain.request_go(s.t)
        s.tick()                                        # 첫 구간 시작점 = (0,0)
        s.x, s.y = 2.4, 10.5                            # 반경 2 m 밖, 끝선은 넘음 (옆 2.4 m > 1.5 이면 불인정)
        s.tick()
        self.assertEqual(s.brain.leg, 0, '옆으로 2.4 m 벗어났는데 도달로 봄')
        s.x, s.y = 1.2, 10.5
        s.tick()
        self.assertEqual(s.brain.leg, 1, '끝선을 옆 1.2 m 로 넘었는데 도달로 안 봄')

    def test_cautious_state_resets_on_new_leg(self):
        """조심 2단계 중 중간점 도달 -> 새 구간에서 조심 모드가 이어지면 안 됨 (이전 구간 along0 로 안 풀림)."""
        rr.PRE_M = 0.0
        s = Sim([(0, 10), (20, 10)])
        s.sense()
        s.brain.request_go(s.t)
        s.tick()
        s.brain.caut.update(since=s.t, last=s.t, along0=8.0, level=2, route=[(9.0, 0.0)], route_t=s.t, route_blk=0.45)
        s.x, s.y = 0.0, 9.0                             # 중간점 반경 안
        s.tick()
        self.assertEqual(s.brain.leg, 1)
        self.assertEqual(s.brain.caut['level'], 0, f'새 구간에 조심 모드 남음: {s.brain.caut}')
        self.assertIsNone(s.brain.caut['since'])
        self.assertIsNone(s.brain.caut.get('route'))

    def test_guard_ignores_slow_speed_while_yielding(self):
        """가로지르는 배에 양보(일부러 저속) 중엔 걸림으로 판정하지 않음."""
        rr.PRE_M = 0.0
        s = Sim([(0, 40)])
        s.sense()
        s.brain.request_go(s.t)
        s.brain.t_go -= 10.0                            # 감시 시작 시간 지남
        b = s.brain
        b.leg_start = (LAT0, LON0)
        b.last_cmd = (rr.YIELD_SPD, 0.0)
        b.spd = 0.05
        b.cross.update(mode='YIELD', until=s.t + 99)
        b.psi_hist = [(s.t - 2.0, 0.0), (s.t, 0.0)]
        for i in range(30):
            r = b._contact_guard(s.t + i * 0.1, b.leg_start, b.wps[0])
            self.assertIsNone(r, f'양보 중 걸림 판정: {r}')
        b.cross['mode'] = None                          # 양보 아니면 같은 상태에서 걸림 판정됨 (대조군)
        r = None
        for i in range(30):
            r = r or b._contact_guard(s.t + 3 + i * 0.1, b.leg_start, b.wps[0])
        self.assertIsNotNone(r, '양보 아닐 때도 걸림 판정 안 됨')

    def test_gps_coast_never_reverses(self):
        """걸림 후진 중 GPS 끊김 -> 버티기 출력은 0 이상 (안 보이는 뒤로 후진 금지)."""
        s = Sim([(0, 60)])
        s.sense()
        s.brain.request_go(s.t)
        s.run(8.0, until_done=False)
        s.gps_on = False
        s.run(1.0, until_done=False)                    # GPS_TIMEOUT 1초 전까지는 평소 주행이 last_cmd 를 덮어씀
        s.brain.last_cmd = (rr.CG_BACK_SPD, 0.0)        # 끊긴 순간 걸림 후진 중이었다고 가정
        s.run(1.0, until_done=False)
        self.assertIn('GPS 끊김', s.hist[-1][6])
        self.assertGreaterEqual(min(h[1] for h in s.hist[-10:]), 0.0, f'GPS 끊김 중 후진: {s.hist[-1][6]}')

    def test_obstacle_course_integration(self):
        """회피 엔진 + 주행 로직 묶음. 엔진 검증은 팀 시뮬이 기준 - 여기선 완주와 비충돌만 확인."""
        obs = [(0.3, 10, 0.3), (-1.2, 16, 0.3), (1.0, 21, 0.3)]
        s = Sim([(0, 30)], obstacles=obs)
        s.sense()
        s.brain.request_go(s.t)
        s.run(120.0)
        self.assertIsNotNone(s.brain.done_t, '장애물 코스 완주 못 함:\n' + '\n'.join(s.logs[-10:]))
        self.assertGreater(s.min_clear, 0.0, f'장애물과 충돌 (최소 여유 {s.min_clear:.2f} m)')
        print(f'\n  [장애물 코스] 완주 {s.brain.done_t - s.brain.t_go:.1f}초, 최소 여유 {s.min_clear:.2f} m')


class ContactGuardTest(unittest.TestCase):
    """sim_core (선체 충돌 + 선수 라이다) 시나리오로 10초 접촉 실격 방지 확인."""

    def setUp(self):
        import sim_core
        self.saved = (rr.CONTACT_GUARD, rr.TACTICS, rr.LIDAR_FWD, sim_core.NS['M5_MEM_SEC'], rr.CAM_RED)

    def tearDown(self):
        import sim_core
        rr.CONTACT_GUARD, rr.TACTICS, rr.LIDAR_FWD, sim_core.NS['M5_MEM_SEC'], rr.CAM_RED = self.saved

    def _run(self, name, guard, tactics=True, lidar=None, mem=None, logs=None):
        """lidar/mem = None 이면 레이스 기본값 (현재 보정 0 + 기억 0, 11/26 사용자 결정)."""
        import sim_core
        rr.CONTACT_GUARD, rr.TACTICS = guard, tactics
        rr.LIDAR_FWD = self.saved[2] if lidar is None else lidar
        sim_core.NS['M5_MEM_SEC'] = self.saved[3] if mem is None else mem
        s = sim_core.make_sim(name, log=logs.append if logs is not None else None)
        s.go()
        s.run(180.0)
        return s

    def test_engine_alone_reproduces_10s_contact(self):
        saved = rr.RACE_SPEED
        rr.RACE_SPEED = 0.85                      # 시나리오 검증은 가속 켠 원래 조건으로 (기본 0.70 이면 엔진만으로도 덜 박음)
        try:
            r = self._run('narrow_gap', False, False, lidar=0.0, mem=0.0).result()
        finally:
            rr.RACE_SPEED = saved
        self.assertGreaterEqual(r['contact_max'], 10.0, f'가드 없이도 10초 접촉이 안 나옴 - 시나리오 확인 필요: {r}')

    def test_guard_and_tactics_keep_contact_short_and_finish(self):
        import sim_core
        for name in sim_core.SCENARIOS:
            r = self._run(name, True).result()
            self.assertTrue(r['done'], f'{name} 완주 못 함: {r}')
            self.assertLess(r['contact_max'], 5.0, f'{name} 연속 접촉 5초 넘음 (실격 10초 대비 여유 부족): {r}')

    def test_no_push_through_in_narrow_gap(self):
        r = self._run('narrow_gap', True).result()
        self.assertLessEqual(r['contact_events'], 2, f'좁은 틈에서 여러 번 부딪힘 (밀고 가기 남아 있음?): {r}')

    def test_camera_avoids_low_tube_lidar_cannot_see(self):
        """11/27 연습 재현: 물에 납작하게 뜬 튜브(라이다 X). 카메라 끄면 박고, 켜면 안 박음."""
        rr.CAM_RED = False
        r0 = self._run('low_tube', True).result()
        self.assertGreater(r0['contact_events'], 0, f'카메라 없이도 안 박음 - 시나리오가 재현 못 함: {r0}')
        rr.CAM_RED = True
        logs = []
        r = self._run('low_tube', True, logs=logs).result()
        self.assertTrue(r['done'], r)
        self.assertEqual(r['contact_events'], 0, f'카메라로 본 튜브에 접촉: {r}')
        self.assertTrue(any('카메라 빨간 물체' in l for l in logs), '카메라 탐지를 안 씀')
        # 주행 리뷰가 셀 수 있게 새 물체마다 '발견 #N' 한 줄 (같은 물체를 매 주기 찍지 않음)
        found = [l for l in logs if '카메라 빨간 물체 발견 #' in l]
        self.assertGreaterEqual(len(found), 1)
        self.assertLessEqual(len(found), 20, f'같은 물체를 반복 기록하는 듯: {len(found)}줄')

    def test_overtake_when_feasible_and_win(self):
        """0.7 m/s 로 앞서 가는 배: 계산상 앞지를 수 있음 -> 추월해서 상대보다 먼저 도착."""
        logs = []
        s = self._run('opponent_ahead', True, logs=logs)
        r = s.result()
        self.assertTrue(any('추월 결정' in l for l in logs), '추월 결정을 안 함:\n' + '\n'.join(logs[-10:]))
        self.assertTrue(any('추월 완료' in l for l in logs), '추월을 끝내지 못함:\n' + '\n'.join(logs[-10:]))
        m = s.movers[0]
        their = (40 - m.path[0][1]) / m.speed
        self.assertLess(r['time'], their, f'추월했는데 상대보다 늦게 도착: 나 {r["time"]} / 상대 {their:.1f}')
        self.assertEqual(r['contact_events'], 0, r)
        self.assertGreaterEqual(r['boat_clear'], 1.0, r)

    def test_follow_when_overtake_impossible(self):
        """0.8 m/s 로 앞서 가는 배: 남은 거리로 못 앞지름 -> 무리하지 않고 간격 두고 따라감."""
        logs = []
        r = self._run('opponent_fast', True, logs=logs).result()
        self.assertTrue(any('따라가기' in l for l in logs), '따라가기 판단 없음:\n' + '\n'.join(logs[-10:]))
        self.assertFalse(any('추월 결정' in l for l in logs), '못 앞지르는데 추월 시도')
        self.assertEqual(r['contact_events'], 0, r)
        self.assertGreaterEqual(r['boat_clear'], 2.0, f'따라가는 간격이 너무 좁음: {r}')

    def test_tracker_labels_only_opponents_as_boats(self):
        import sim_core
        for name, sc_ in sim_core.SCENARIOS.items():
            s = self._run(name, True)
            n_boat_ids = {tr.id for tr in s.brain.trk.boats()} | s.brain.ovt_ids
            if not sc_.get('movers'):
                self.assertFalse(n_boat_ids, f'{name}: 부표/벽을 배로 오판 {n_boat_ids}')

    def test_overtake_keeps_wide_berth(self):
        for name in ('opponent_stall', 'opponent_slow'):
            r = self._run(name, True).result()
            self.assertGreaterEqual(r['boat_clear'], 1.0, f'{name}: 상대 배와 1 m 안으로 붙음 {r}')
            r0 = self._run(name, True, False).result()
            self.assertGreater(r['boat_clear'], r0['boat_clear'] + 0.3, f'{name}: 전술이 간격을 넓히지 못함 {r0} -> {r}')

    def _real(self, sim, speed=0.70):
        """실제 배 운동(명령 1.0 -> 2.6 m/s, 회전 0.5 rad/s, 11/27 로그)으로 --speed 0.70 주행."""
        import sim_core
        saved = rr.RACE_SPEED
        rr.RACE_SPEED = speed
        try:
            sim.V_GAIN, sim.YAW_GAIN = sim_core.REAL_DYN
            sim.go()
            sim.run(180.0)
        finally:
            rr.RACE_SPEED = saved
        return sim

    def test_missed_point_turns_back(self):
        """실제 배 운동에서 최종점을 반경 밖으로 지나침 -> 예전엔 끝없이 멀어짐(117 m). 지금은 돌아와서 도달."""
        import sim_core
        saved = rr.TURN_SLOW_SPD, rr.FINISH_HALF
        rr.TURN_SLOW_SPD = 0.0                    # 크게 꺾을 때 감속을 끄면 이 코스는 최종점을 옆 1.6 m 로 지나침 -> 돌아오는 것만 시험
        rr.FINISH_HALF = 0.0                      # 도착선이면 옆 1.6 m 통과도 완주라 반경 판정만으로 시험
        try:
            s = self._real(sim_core.Sim([(0, 32)], obstacles=sim_core.random_field(9, True)))
        finally:
            rr.TURN_SLOW_SPD, rr.FINISH_HALF = saved
        r = s.result()
        self.assertTrue(r['done'], f'지나친 점으로 못 돌아옴: {r}')
        self.assertGreaterEqual(s.brain.overshoots, 1, '이 코스는 한 번 지나쳐야 정상 (시나리오 확인)')

    def test_bumper_hold_still_counts_as_stuck(self):
        """범퍼가 전진을 막은 채 부표에 붙어 있으면 걸림으로 봐야 함 (예전: 74.6초 접촉 = 실격)."""
        import sim_core
        r = self._real(sim_core.make_sim('dense_field', seed=1)).result()
        self.assertLess(r['contact_max'], 8.0, f'범퍼에 막힌 채 오래 접촉: {r}')

    def test_bukhang_practice_tube(self):
        """북항 실측 코스(11/27 연습 재현, 실제 배 운동): 카메라 끄면 그날처럼 박고, 켜면 안 박음."""
        rr.CAM_RED = False
        r0 = self._run('bukhang_1127', True).result()
        self.assertGreater(r0['contact_events'], 0, f'연습 접촉 재현 안 됨: {r0}')
        rr.CAM_RED = True
        r = self._run('bukhang_1127', True).result()
        self.assertTrue(r['done'], r)
        self.assertEqual(r['contact_events'], 0, f'카메라 켜고도 튜브 접촉: {r}')

    def test_finish_line_counts_off_center_crossing(self):
        """최종점 도착선: 최종점 옆 2.5 m 로 선을 넘어도 완주 (반경 1.5 m 밖). 중간점은 그대로 반경/끝선 1.5 m."""
        import sim_core
        s = sim_core.Sim([(2.5, 20)], obstacles=[(2.5, 12, 0.3), (1.4, 12.2, 0.3), (3.6, 12.2, 0.3), (2.5, 16, 0.3)])
        s.go()
        s.run(120.0)
        self.assertTrue(s.result()['done'], s.result())
        self.assertTrue(any('도착선 통과' in l or '최종점' in l for l in s.logs))

    def test_crossing_boat_no_contact(self):
        for name in ('opponent_cross', 'opponent_cross_late'):
            r = self._run(name, True).result()
            self.assertEqual(r['contact_events'], 0, f'{name}: 가로지르는 배와 접촉 {r}')


class ObsRecordTest(unittest.TestCase):
    """주행 리뷰 라이다 화면용 스냅샷 (allinone_obs_*.jsonl) - 주행에는 영향 없음"""

    def test_path_from_allinone_log_closure(self):
        class Node:
            pass
        node = Node()
        node.evf = type('F', (), {'name': '/home/x/allinone_events_1128_091915.txt'})()

        def log(msg, _n=node):                 # 올인원 main 의 log 처럼 노드를 붙잡은 클로저
            return node
        self.assertEqual(rr.obs_path_for(log), '/home/x/allinone_obs_1128_091915.jsonl')
        self.assertIsNone(rr.obs_path_for(print))

    def _record(self, name, sec):
        import json
        import tempfile
        import shutil
        import sim_core
        d = tempfile.mkdtemp()
        try:
            s = sim_core.make_sim(name)
            s.brain._obs_path = os.path.join(d, 'allinone_obs_test.jsonl')
            s.go()
            s.run(sec)
            s.brain._obs_f.close()
            with open(s.brain._obs_path, encoding='utf-8') as f:
                return [json.loads(l) for l in f]
        finally:
            shutil.rmtree(d, ignore_errors=True)

    def test_snapshots_lidar(self):
        recs = self._record('narrow_gap', 30.0)
        self.assertGreater(len(recs), 100)                             # 0.2초마다
        r = recs[-1]
        self.assertEqual(len(r['scan']), 360 // rr.OBS_BIN_DEG)
        self.assertTrue(any(v > 0 for rec in recs for v in rec['scan']), '라이다 점이 하나도 안 찍힘')
        self.assertIn('trk', r)
        self.assertTrue(any(rec['trk'] for rec in recs), '추적 물체가 하나도 안 찍힘')

    def test_snapshots_camera_points_expire(self):
        recs = self._record('low_tube', 40.0)                          # 라이다엔 안 보이는 튜브
        self.assertTrue(any(rec.get('cam') for rec in recs), '카메라 빨간 점이 하나도 안 찍힘')
        ages = [c[2] for rec in recs for c in rec.get('cam', [])]
        self.assertLessEqual(max(ages), rr.CAM_RED_MEM + 0.5)           # 기억 시간 지나면 지워짐


if __name__ == '__main__':
    unittest.main()
