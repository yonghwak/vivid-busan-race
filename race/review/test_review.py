#!/usr/bin/env python3
"""가짜 한 판(로그 + 육상 영상 + 배 카메라 JPG)으로 parse_log / extract / record_cam 변환을 검증.
    cd race/review && python3 -m unittest test_review      (ffmpeg 필요)
"""
import os
import shutil
import subprocess
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import parse_log  # noqa: E402
from record_cam import image_to_bgr, stamp_name  # noqa: E402

GO = 14 * 3600 + 5 * 60      # 14:05:00
LAT0, LON0 = 35.1, 129.04


def hms(s):
    return f'{int(s // 3600):02d}:{int(s % 3600 // 60):02d}:{s % 60:05.2f}'


def make_run(d, GO=GO, stamp='1127_140400'):
    """출발 14:05:00, 북쪽으로 0.8 m/s. 40~49초 걸림, 60~64초 갈팡질팡, 70~71.5초 GPS 끊김, 100.2초 완주."""
    rows = ['time,t,task,phase,sub,lat,lon,heading_deg,speed,fwd,turn,cam_obstacles,gps_ok,info']
    y = 0.0
    for i in range(-50, 1050):
        t = i / 10
        spd, fwd, turn, gps, info = 0.8, 0.7, 0.0, 1, f'[구간 1/2 {max(t, 0):.0f}초] 직진'
        if t < 0:
            spd, fwd, info = 0.0, 0.0, '출발 대기 (엔터)'
        elif t < 2:
            info = f'출발 직진 {t:.1f}초 / 2.0 m'
        elif 40 <= t < 49:
            spd, fwd = 0.05, 0.6
        elif 60 <= t < 64:
            turn = 0.3 if int(t * 2) % 2 else -0.3
        elif 70 <= t < 71.5:
            gps = 0
        y += spd * 0.1
        lat = LAT0 + y / 111320.0
        rows.append(f'{hms(GO + t)},{t + 5:.2f},avoid,TASK,,{lat:.8f},{LON0:.8f},0.0,{spd:.2f},'
                    f'{fwd:.2f},{turn:.2f},0,{gps},"{info}"')
    with open(os.path.join(d, f'allinone_log_{stamp}.csv'), 'w', encoding='utf-8') as f:
        f.write('\n'.join(rows) + '\n')
    ev = [
        (GO - 60, '  중간점 1: 35.1003000, 129.0400000'),
        (GO - 60, '  최종점 2: 35.1007000, 129.0400000'),
        (GO, '★★★ 출발 신호 - 레이스 시작 (구간 2개) ★★★'),
        (GO + 2, '[출발] 직진 끝 (2.0 m) -> 구간 주행'),
        (GO + 41, '[구간 1/2 41초] 걸림 감지 (명령 0.60, 속도 0.05 m/s, 1.5초)'),
        (GO + 43, '[구간 1/2 43초] 걸림 복구 끝 -> 엔진 주행 재개'),
        (GO + 55, '[구간 1/2 55초] 중간점 1 도달 (반경) - 55.3초'),
        (GO + 100, '[구간 2/2 100초] 최종점 2 도달 (반경) - 100.2초'),
        (GO + 100, '★★★ 완주 100.2초 (남은 200초) ★★★'),
    ]
    with open(os.path.join(d, f'allinone_events_{stamp}.txt'), 'w', encoding='utf-8') as f:
        for t, m in ev:
            f.write(f'{hms(t)[:8]} {m}\n')


def ff(*a):
    subprocess.run(['ffmpeg', '-v', 'error', '-y', *a], check=True)


class CamRed(unittest.TestCase):
    """race_run 의 '카메라 빨간 물체 발견 #N' 을 세고, CSV cam_obstacles 로 카메라가 본 구간을 잡는다"""

    def test_counted_and_spans(self):
        import csv
        import parse_log
        d = tempfile.mkdtemp()
        try:
            make_run(d)
            with open(os.path.join(d, 'allinone_events_1127_140400.txt'), 'a', encoding='utf-8') as f:
                f.write('14:05:20 [구간 1/2 20초]카메라 빨간 물체 발견 #1 (2.4 m, +12도) -> 가상 장애물로 피함\n')
                f.write('14:05:31 [구간 2/2 31초]카메라 빨간 물체 발견 #2 (3.1 m, -5도) -> 가상 장애물로 피함\n')
            p = os.path.join(d, 'allinone_log_1127_140400.csv')
            with open(p, newline='', encoding='utf-8') as f:
                rows = list(csv.DictReader(f))
            for r in rows:
                if '14:05:20' <= r['time'] < '14:05:22':
                    r['cam_obstacles'] = '5'
            with open(p, 'w', newline='', encoding='utf-8') as f:
                w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
                w.writeheader()
                w.writerows(rows)
            tl = parse_log.build(d)
            self.assertEqual(tl['cam']['n_found'], 2)
            self.assertEqual([e['t'] for e in tl['events'] if e['kind'] == 'CAM_RED'], [20.0, 31.0])
            self.assertEqual(len(tl['cam']['spans']), 1)
            self.assertEqual(tl['cam']['max_pts'], 5)
            self.assertIn('cam', tl['states'][0])
            with open(os.path.join(d, 'summary.md'), encoding='utf-8') as f:
                self.assertIn('발견 2회', f.read())
        finally:
            shutil.rmtree(d, ignore_errors=True)


@unittest.skipUnless(shutil.which('ffmpeg'), 'ffmpeg 없음')
class ReviewPipeline(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.d = tempfile.mkdtemp()
        make_run(cls.d)
        # 육상 영상: 출발 신호가 영상 10초에 나옴, 총 115초
        cls.video = os.path.join(cls.d, 'shore.mp4')
        ff('-f', 'lavfi', '-i', 'testsrc=size=320x240:rate=5:duration=115', '-pix_fmt', 'yuv420p', cls.video)
        # 배 카메라: 출발 3초 전부터 2 fps, 파일명 = Jetson 시계. 80~90초는 녹화 끊김
        cam = os.path.join(cls.d, 'cam', '1127_140455')
        os.makedirs(cam)
        seq = os.path.join(cls.d, 'seq')
        os.makedirs(seq)
        ff('-f', 'lavfi', '-i', 'testsrc=size=320x240:rate=2:duration=108', os.path.join(seq, '%04d.jpg'))
        for i, f in enumerate(sorted(os.listdir(seq))):
            t = -3 + i * 0.5
            if 80 <= t < 90:
                continue
            s = GO + t
            name = f'{int(s // 3600):02d}{int(s % 3600 // 60):02d}{int(s % 60):02d}_{int(round(s % 1 * 1000)):03d}.jpg'
            shutil.move(os.path.join(seq, f), os.path.join(cam, name))
        cls.tl = parse_log.build(cls.d)
        r = subprocess.run([sys.executable, os.path.join(HERE, 'extract.py'), cls.d, '--video', cls.video,
                            '--go-at', '0:10', '--onboard', os.path.join(cls.d, 'cam')],
                           stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
        cls.extract_out = r.stdout + r.stderr
        cls.extract_rc = r.returncode

    @classmethod
    def tearDownClass(cls):
        shutil.rmtree(cls.d, ignore_errors=True)

    def kinds(self):
        return {a['kind'] for a in self.tl['anomalies']}

    def test_go_from_csv_precise(self):
        self.assertEqual(self.tl['go_source'], 'csv')
        self.assertAlmostEqual(self.tl['go_sod'], GO, places=1)

    def test_waypoints_and_finish(self):
        self.assertEqual(len(self.tl['waypoints']), 2)
        self.assertAlmostEqual(self.tl['finish_t'], 100.2)
        wp = [e for e in self.tl['events'] if e['kind'] == 'WAYPOINT']
        self.assertAlmostEqual(wp[0]['t'], 55.3)

    def test_event_kinds(self):
        k = [e['kind'] for e in self.tl['events']]
        for want in ('GO', 'PRE_DONE', 'STUCK', 'STUCK_END', 'WAYPOINT', 'FINAL', 'FINISH'):
            self.assertIn(want, k)

    def test_stall_detected_with_dq_risk(self):
        st = [a for a in self.tl['anomalies'] if a['kind'] == 'STALL']
        self.assertEqual(len(st), 1)
        self.assertAlmostEqual(st[0]['t0'], 40.0, delta=0.15)
        self.assertEqual(st[0]['sev'], 'DQ위험')

    def test_oscillation_and_gps(self):
        self.assertIn('OSCILLATION', self.kinds())
        self.assertIn('GPS_LOSS', self.kinds())
        self.assertNotIn('FALSE_START', self.kinds())
        self.assertNotIn('HEADING_BIAS', self.kinds())   # 북쪽 진행 + 선수 0° -> 일치

    def test_outputs_exist(self):
        for f in ('timeline.json', 'summary.md', 'track.svg'):
            self.assertTrue(os.path.exists(os.path.join(self.d, f)), f)
        with open(os.path.join(self.d, 'summary.md'), encoding='utf-8') as f:
            s = f.read()
        self.assertIn('완주 100.2초', s)
        self.assertIn('STALL', s)

    def test_extract_ran(self):
        self.assertEqual(self.extract_rc, 0, self.extract_out)
        sh = os.listdir(os.path.join(self.d, 'sheets'))
        self.assertIn('overview_shore.jpg', sh)
        self.assertIn('overview_onboard.jpg', sh)
        self.assertTrue(any('STALL' in f and 'shore' in f for f in sh))
        self.assertTrue(any('STALL' in f and 'onboard' in f for f in sh))
        self.assertTrue(any('STALL+STUCK' in f for f in sh), sh)     # 겹친 구간은 합쳐짐
        with open(os.path.join(self.d, 'frames_index.md'), encoding='utf-8') as f:
            idx = f.read()
        self.assertIn('STALL', idx)
        self.assertIn('속도 0.05', idx)

    def test_shore_frame_at_go(self):
        self.assertTrue(os.path.exists(os.path.join(self.d, 'frames', 'shore', 't+000.0s.jpg')))

    def test_onboard_gap_skipped(self):
        fr = os.listdir(os.path.join(self.d, 'frames', 'onboard'))
        self.assertTrue(any(x.startswith('t+040') for x in fr))
        self.assertFalse(any(x.startswith('t+084') for x in fr))   # 녹화 끊긴 구간은 비움


@unittest.skipUnless(shutil.which('ffmpeg'), 'ffmpeg 없음')
class Match(unittest.TestCase):
    """영상 촬영 시각 메타데이터 -> 그 판 로그 찾기"""
    @classmethod
    def setUpClass(cls):
        import datetime
        import match
        cls.m = match
        cls.d = tempfile.mkdtemp()
        logs = os.path.join(cls.d, 'logs')
        os.makedirs(os.path.join(logs, 'race_cam', '1127_140455'))
        with open(os.path.join(logs, 'race_cam', '1127_140455', '140530_000.jpg'), 'wb') as f:
            f.write(b'\xff\xd8')                                        # 14:05:00 출발 때 녹화 중
        os.makedirs(os.path.join(logs, 'race_cam', '1127_150000'))   # 다른 판 카메라
        make_run(logs)                                                 # 출발 14:05:00
        make_run(logs, GO + 600, '1127_141400')                        # 출발 14:15:00

        def vid(name, *meta):
            p = os.path.join(cls.d, name)
            ff('-f', 'lavfi', '-i', 'testsrc=size=160x120:rate=1:duration=30', *meta, '-movflags', 'use_metadata_tags', p)
            return p
        cls.v_apple = vid('a.mov', '-metadata', 'com.apple.quicktime.creationdate=2026-11-27T14:04:50+0900')
        local = datetime.datetime(2026, 11, 27, 14, 14, 58).astimezone()
        utc = local.astimezone(datetime.timezone.utc).strftime('%Y-%m-%dT%H:%M:%S.000000Z')
        cls.v_utc = vid('b.mp4', '-metadata', f'creation_time={utc}')
        cls.v_none = vid('c.mp4')
        cls.runs = match.runs_in(logs)
        cls.logs = logs

    @classmethod
    def tearDownClass(cls):
        shutil.rmtree(cls.d, ignore_errors=True)

    def test_two_runs_found(self):
        self.assertEqual(len(self.runs), 2)

    def test_apple_tag(self):
        r = self.m.match(self.v_apple, self.runs, 0.0)
        self.assertTrue(r['ok'], r)
        self.assertIn('140400', r['csv'])
        self.assertAlmostEqual(r['go_at'], 10.0, delta=0.2)

    def test_utc_creation_time(self):
        r = self.m.match(self.v_utc, self.runs, 0.0)
        self.assertTrue(r['ok'], r)
        self.assertIn('141400', r['csv'])
        self.assertAlmostEqual(r['go_at'], 2.0, delta=0.2)

    def test_late_recording(self):
        # 실제 1127 연습: 출발 1.1초 뒤에 녹화 시작 -> 끝기준으로 빠지면 안 됨 (go_at 음수)
        p = os.path.join(self.d, 'late.mov')
        ff('-f', 'lavfi', '-i', 'testsrc=size=160x120:rate=1:duration=30', '-metadata',
           'com.apple.quicktime.creationdate=2026-11-27T14:05:01+0900', '-movflags', 'use_metadata_tags', p)
        r = self.m.match(p, self.runs, 0.0)
        self.assertTrue(r['ok'], r)
        self.assertTrue(r['basis'].endswith('시작기준'), r)
        self.assertAlmostEqual(r['go_at'], -1.0, delta=0.2)

    def test_clock_offset(self):
        # Jetson 이 폰보다 12초 빠르면, 폰 기준 출발 14:04:48 -> 녹화 시작(14:04:50) 2초 전
        # = 출발 뒤에 녹화를 누른 것 -> 시작기준, 영상 -2초
        r = self.m.match(self.v_apple, self.runs, 12.0)
        self.assertTrue(r['basis'].endswith('시작기준'), r)
        self.assertAlmostEqual(r['go_at'], -2.0, delta=0.2)
        # 아이폰인데 출발이 녹화 시작보다 30초 넘게 앞이면 못 찾음
        self.assertFalse(self.m.match(self.v_apple, self.runs, 45.0)['ok'])
        # 아이폰이 아닌 폰(creation_time): 녹화 시작 14:14:58 - 10초에 출발로 보이면
        # 시작기준(-1초 이내)이 안 맞으니 '녹화 끝을 적는 폰'(끝기준)으로 먼저 본다 -> 영상 20초
        r = self.m.match(self.v_utc, self.runs, 12.0)
        self.assertTrue(r['basis'].endswith('끝기준'), r)
        self.assertAlmostEqual(r['go_at'], 20.0, delta=0.2)
        # Jetson 이 5초 느리면 폰 기준 14:05:05 -> 영상 15초
        r = self.m.match(self.v_apple, self.runs, -5.0)
        self.assertAlmostEqual(r['go_at'], 15.0, delta=0.2)

    def test_no_metadata(self):
        r = self.m.match(self.v_none, self.runs, 0.0)
        self.assertFalse(r['ok'])

    def test_stale_cam_not_linked(self):
        # 11/28 2번째 판: record_cam 을 안 켠 판에 앞 판 카메라 폴더(출발 전에 끝남)가 붙으면 안 됨
        self.assertTrue(self.m.find_cam(self.logs, 14 * 3600 + 5 * 60, '1127').endswith('1127_140455'))
        self.assertIsNone(self.m.find_cam(self.logs, 14 * 3600 + 15 * 60, '1127'))   # 14:15 판 - 14:05:30 에 끝난 폴더

    def test_setup_links_cam(self):
        r = self.m.match(self.v_apple, self.runs, 0.0)
        d, cam = self.m.setup(r, self.logs, os.path.join(self.d, 'runs'))
        self.assertTrue(cam.endswith('1127_140455'))
        self.assertTrue(os.path.exists(os.path.join(d, 'shore.mov')))
        self.assertTrue(os.path.exists(os.path.join(d, 'cam')))
        self.assertEqual(parse_log.build(d)['go_source'], 'csv')


class Convert(unittest.TestCase):
    def test_bgra_and_rgb(self):
        w, h = 4, 2
        img = image_to_bgr('bgra8', h, w, w * 4, bytes([10, 20, 30, 255] * w * h))
        self.assertEqual(img.shape, (2, 4, 3))
        self.assertEqual(tuple(int(v) for v in img[0, 0]), (10, 20, 30))
        rgb = bytes([30, 20, 10] * w * h)
        self.assertEqual(tuple(int(v) for v in image_to_bgr('rgb8', h, w, w * 3, rgb)[1, 3]), (10, 20, 30))

    def test_step_padding(self):
        w, h, step = 3, 2, 12          # 행 끝에 패딩 3바이트
        row = bytes([1, 2, 3] * w + [9, 9, 9])
        img = image_to_bgr('bgr8', h, w, step, row * h)
        self.assertEqual(img.shape, (2, 3, 3))
        self.assertEqual(int(img.max()), 3)

    def test_unknown_encoding(self):
        self.assertIsNone(image_to_bgr('32FC1', 1, 1, 4, bytes(4)))

    def test_stamp_name_sortable(self):
        import datetime
        self.assertEqual(stamp_name(datetime.datetime(2026, 11, 27, 14, 5, 3, 45000)), '140503_045.jpg')


if __name__ == '__main__':
    unittest.main()
