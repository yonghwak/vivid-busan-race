#!/usr/bin/env python3
"""
영상만 던져 주면 -> 그 영상에 찍힌 판의 Jetson 로그를 찾아서 run 폴더를 만든다

전제: 그날 Jetson 로그를 통째로 race/review/logs/ 에 복사해 둠 (allinone_log_*.csv, allinone_events_*.txt, race_cam/)
원리: 폰 영상의 '촬영 시작 시각'(메타데이터) 구간 안에 로그의 '출발 순간'이 들어가는 판을 찾는다.
      -> 영상 속 출발 시각(go-at) 추정치 = 출발 순간 - 촬영 시작
      폰 시계와 Jetson 시계가 다르면 --offset (Jetson - 폰, 초) 로 보정.
      추정치는 ±1~2초 틀릴 수 있다 -> extract 전에 출발 전후 프레임을 보고 확정할 것 (SKILL.md)

카톡으로 받은 영상은 촬영 시각 메타데이터가 지워진다 -> 원본(에어드롭/USB/구글드라이브 원본)으로 받을 것.

사용:
  python3 match.py 영상1.mov 영상2.mp4                 # logs/ 에서 찾기, 결과만 출력
  python3 match.py videos/*.MOV --offset 12.5 --setup  # runs/<MMDD_HHMM>/ 만들고 로그·영상·배카메라 연결
"""
import argparse
import datetime
import glob
import json
import os
import re
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import parse_log  # noqa: E402

CSV_NAME = re.compile(r'allinone_log_(\d{2})(\d{2})_(\d{6})\.csv$')
CAM_DIR = re.compile(r'(\d{2})(\d{2})_(\d{6})$')
CAM_SHOT = re.compile(r'^(\d{2})(\d{2})(\d{2})_(\d{3})\.jpg$')      # record_cam 사진 HHMMSS_mmm.jpg


def video_start(path):
    """(촬영 시작 datetime(로컬), 길이 초, 근거). 메타데이터 없으면 (None, 길이, 이유)"""
    r = subprocess.run(['ffprobe', '-v', 'error', '-show_entries', 'format=duration:format_tags', '-of', 'json', path],
                       stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    try:
        fmt = json.loads(r.stdout)['format']
    except (ValueError, KeyError):
        return None, 0.0, 'ffprobe 실패'
    dur = float(fmt.get('duration', 0) or 0)
    tags = {k.lower(): v for k, v in (fmt.get('tags') or {}).items()}
    apple = tags.get('com.apple.quicktime.creationdate')
    if apple:                      # 아이폰: 로컬 시각 + 시간대
        try:
            d = datetime.datetime.strptime(apple, '%Y-%m-%dT%H:%M:%S%z')
            return d.astimezone().replace(tzinfo=None), dur, 'apple'
        except ValueError:
            pass
    ct = tags.get('creation_time')
    if ct:                         # 대부분 UTC
        for f in ('%Y-%m-%dT%H:%M:%S.%fZ', '%Y-%m-%dT%H:%M:%SZ'):
            try:
                d = datetime.datetime.strptime(ct, f)
                return d.replace(tzinfo=datetime.timezone.utc).astimezone().replace(tzinfo=None), dur, 'creation_time'
            except ValueError:
                continue
        return None, dur, f'creation_time 형식 모름 ({ct})'
    return None, dur, '촬영 시각 메타데이터 없음 (카톡으로 받은 영상?)'


def runs_in(log_dir):
    """로그 폴더의 판 목록: [(csv경로, events경로, MMDD, 출발 sod)]"""
    out = []
    for csv_path in sorted(glob.glob(os.path.join(log_dir, '**', 'allinone_log_*.csv'), recursive=True)):
        m = CSV_NAME.search(csv_path)
        if not m:
            continue
        ev = csv_path.replace('allinone_log_', 'allinone_events_').replace('.csv', '.txt')
        ev = ev if os.path.exists(ev) else None
        try:
            rows = parse_log.read_csv(csv_path)
            go, _ = parse_log.find_go(rows, parse_log.read_events(ev))
        except (SystemExit, Exception):       # 깨진 로그 하나가 목록 전체를 막지 않게
            continue
        if go is None:
            continue               # 출발 안 한 실행 (점검만 하고 끈 것)
        out.append((csv_path, ev, m.group(1) + m.group(2), go))
    return out


def sod_of(d):
    return d.hour * 3600 + d.minute * 60 + d.second + d.microsecond / 1e6


LATE_REC = 30.0                # 출발 신호 뒤 이만큼(초) 늦게 녹화 시작해도 같은 판으로 본다


def match(video, runs, offset):
    start, dur, src = video_start(video)
    if start is None:
        return {'video': video, 'ok': False, 'why': src}
    mmdd = start.strftime('%m%d')
    cands = []
    for csv_path, ev, day, go in runs:
        if day != mmdd:
            continue
        go_phone = go - offset                 # Jetson 시각 -> 폰 시각
        v_start, v_end = sod_of(start), sod_of(start) - dur
        # (순위, 녹화 시작 시각, 허용 하한). 아이폰(apple 태그)은 항상 '녹화 시작'을 적는다.
        # 다른 폰은 '녹화 끝'을 적기도 해서 끝기준도 본다. 출발 뒤에 녹화를 누르는 일(go_at < 0)도 흔하다.
        if src == 'apple':
            tries = ((0, v_start, -LATE_REC),)
        else:
            tries = ((0, v_start, -1.0), (1, v_end, -1.0), (2, v_start, -LATE_REC))
        for rank, v0, lo in tries:
            go_at = go_phone - v0
            if lo <= go_at <= dur:
                cands.append((rank, abs(go_at - dur / 2), csv_path, ev, go, round(go_at, 1)))
                break
    if not cands:
        return {'video': video, 'ok': False,
                'why': f'촬영 {start:%m/%d %H:%M:%S} ~ +{dur:.0f}초 안에 출발한 로그 없음 (시계 차이면 --offset)'}
    cands.sort()
    rank, _, csv_path, ev, go, go_at = cands[0]
    return {'video': video, 'ok': True, 'csv': csv_path, 'events': ev, 'go_sod': go, 'go_at': go_at,
            'basis': f'{src}/{"끝기준" if rank == 1 else "시작기준"}', 'video_start': start.strftime('%H:%M:%S'),
            'dur': round(dur, 1), 'others': len(cands) - 1}


def find_cam(log_dir, go_sod, mmdd):
    """출발 순간 직전에 시작됐고, 출발 순간에도 아직 찍고 있던 배 카메라 폴더 (race_cam/<MMDD_HHMMSS>).
    11/28 2번째 판: record_cam 을 안 켰는데 앞 판(09:19) 폴더가 '직전에 시작된 폴더'로 잘못 붙었음 -> 마지막 사진 시각도 봄"""
    best = None
    for d in glob.glob(os.path.join(log_dir, '**', 'race_cam', '*'), recursive=True):
        m = CAM_DIR.search(d.rstrip('/'))
        if not m or m.group(1) + m.group(2) != mmdd or not os.path.isdir(d):
            continue
        h = m.group(3)
        t0 = int(h[:2]) * 3600 + int(h[2:4]) * 60 + int(h[4:])
        if t0 > go_sod or (best is not None and t0 <= best[0]):
            continue
        shots = sorted(f for f in os.listdir(d) if CAM_SHOT.match(f))
        if not shots:
            continue
        s = CAM_SHOT.match(shots[-1])
        last = int(s.group(1)) * 3600 + int(s.group(2)) * 60 + int(s.group(3)) + int(s.group(4)) / 1000
        if last < t0:
            last += 86400                                  # 자정 넘김
        if last >= go_sod - 2.0:                           # 출발 순간에 녹화 중이었어야 같은 판
            best = (t0, d)
    return best[1] if best else None


def obs_of(csv_path):
    """같은 날짜시각의 race_run 장애물 스냅샷 allinone_obs_*.jsonl (11/28 부터). 없으면 None"""
    p = os.path.realpath(csv_path).replace('allinone_log_', 'allinone_obs_')
    p = p[:-4] + '.jsonl' if p.endswith('.csv') else p
    return p if os.path.exists(p) else None


def setup(res, log_dir, runs_dir):
    mmdd = CSV_NAME.search(res['csv'])
    mmdd = mmdd.group(1) + mmdd.group(2)
    g = res['go_sod']
    d = os.path.join(runs_dir, f'{mmdd}_{int(g // 3600):02d}{int(g % 3600 // 60):02d}')
    os.makedirs(d, exist_ok=True)

    def link(src, dst):
        p = os.path.join(d, dst)
        if not os.path.lexists(p):
            os.symlink(os.path.abspath(src), p)
    link(res['csv'], os.path.basename(res['csv']))
    if res['events']:
        link(res['events'], os.path.basename(res['events']))
    obs = obs_of(res['csv'])
    if obs:
        link(obs, os.path.basename(obs))            # race_run 장애물 스냅샷 (라이다 화면)
    link(res['video'], 'shore' + os.path.splitext(res['video'])[1].lower())
    cam = find_cam(log_dir, g, mmdd)
    if cam:
        link(cam, 'cam')
    with open(os.path.join(d, 'match.json'), 'w', encoding='utf-8') as f:
        json.dump(dict(res, cam=cam), f, ensure_ascii=False, indent=1)
    return d, cam


def main():
    ap = argparse.ArgumentParser(description='영상 -> 해당 판 로그 찾기')
    ap.add_argument('videos', nargs='+')
    ap.add_argument('--logs', default=os.path.join(HERE, 'logs'), help='Jetson 로그를 복사해 둔 폴더')
    ap.add_argument('--offset', type=float, default=0.0, help='Jetson 시계 - 폰 시계 (초). Jetson 이 12초 빠르면 12')
    ap.add_argument('--setup', action='store_true', help='runs/<이름>/ 폴더를 만들고 연결')
    ap.add_argument('--runs', default=os.path.join(HERE, 'runs'))
    a = ap.parse_args()

    runs = runs_in(a.logs)
    print(f'로그 폴더 {a.logs}: 출발한 판 {len(runs)}개')
    for csv_path, _, _, go in runs:
        print(f'  {os.path.basename(csv_path)}  출발 {int(go // 3600):02d}:{int(go % 3600 // 60):02d}:{go % 60:04.1f}')
    for v in a.videos:
        r = match(v, runs, a.offset)
        if not r['ok']:
            print(f'[못 찾음] {os.path.basename(v)}: {r["why"]}')
            continue
        msg = (f'[찾음] {os.path.basename(v)} (촬영 {r["video_start"]}, {r["dur"]:.0f}초) -> {os.path.basename(r["csv"])}, '
               f'영상 속 출발 추정 {r["go_at"]:.1f}초 ({r["basis"]})')
        if r['others']:
            msg += f' / 후보 {r["others"]}개 더 있음 - 확인 필요'
        print(msg)
        if a.setup:
            d, cam = setup(r, a.logs, a.runs)
            print(f'    -> {d}  (배 카메라: {"있음" if cam else "없음"})')


if __name__ == '__main__':
    main()
