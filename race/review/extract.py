#!/usr/bin/env python3
"""
영상 -> 레이스 시각 기준 프레임 + 이벤트별 묶음 사진 (parse_log.py 다음에 실행)

두 종류 영상을 같은 시간축(출발 신호 = 0초)으로 맞춘다:
  1) 육상 영상 (폰/삼각대):  --video 파일 --go-at 영상에서 출발 신호가 나온 시각 (초 또는 m:ss.s)
  2) 배 카메라 (record_cam.py 가 남긴 JPG 폴더, 파일명 HHMMSS_mmm.jpg = Jetson 시계)
                            --onboard 폴더   -> 로그와 같은 시계라 자동으로 맞음

출력 (run 폴더 안):
  frames/<shore|onboard>/t+047.0s.jpg      개별 프레임 (왼쪽 위에 레이스 시각 표시)
  sheets/<번호>_<종류>_<shore|onboard>.jpg  이상 구간/이벤트 하나당 한 장 (0.5초 간격 묶음)
  sheets/overview_<shore|onboard>.jpg       전체 흐름 (기본 4초 간격)
  frames_index.md                          묶음 사진 목록 + 그 시각 로그 상태 (Claude 가 이걸 보고 사진을 연다)

사용:
  python3 extract.py runs/1127_try1 --video runs/1127_try1/shore.mp4 --go-at 0:23.4
  python3 extract.py runs/1127_try1 --onboard runs/1127_try1/cam
  python3 extract.py runs/1127_try1 --video shore.mp4 --go-at 23.4 --onboard cam   # 둘 다
"""
import argparse
import bisect
import glob
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile

EVERY = 4.0             # 전체 흐름 간격 (초)
DENSE = 0.5             # 이벤트 주변 간격
PAD = 2.0               # 이벤트 앞뒤 여유
MAX_PER_SHEET = 16      # 묶음 한 장 최대 프레임 (넘으면 간격을 넓힘)
WIDTH = 640
KEY_EVENTS = ('WAYPOINT', 'FINAL', 'STUCK', 'CAUTIOUS', 'CAUTIOUS_L2', 'CROSSING', 'RIVAL', 'GPS', 'PRE_DONE')
FONTS = ['/System/Library/Fonts/Supplemental/Arial.ttf', '/System/Library/Fonts/Helvetica.ttc',
         '/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf']


def parse_clock(s):
    """'23.4' / '0:23.4' / '1:02:03' -> 초"""
    parts = [float(p) for p in str(s).split(':')]
    v = 0.0
    for p in parts:
        v = v * 60 + p
    return v


def font():
    return next((f for f in FONTS if os.path.exists(f)), None)


def label_vf(t):
    vf = f'scale={WIDTH}:-2'
    f = font()
    if f:
        vf += (f",drawtext=fontfile='{f}':text='t{t:+.1f}s':x=8:y=8:fontsize=40:"
               f"fontcolor=yellow:box=1:boxcolor=black@0.6:boxborderw=4")
    return vf


def run(cmd):
    r = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
    return r.returncode == 0


def duration(video):
    r = subprocess.run(['ffprobe', '-v', 'error', '-show_entries', 'format=duration', '-of', 'csv=p=0', video],
                       stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    try:
        return float(r.stdout.strip())
    except ValueError:
        raise SystemExit(f'[오류] 영상 길이를 못 읽음: {video}')


def frange(a, b, step):
    out, x = [], a
    while x <= b + 1e-6:
        out.append(round(x, 1))
        x += step
    return out


def windows(tl):
    """묶음 사진을 만들 구간 목록: (이름, t0, t1, 설명)"""
    end = tl['finish_t'] if tl['finish_t'] is not None else tl['last_t']
    W = []
    for a in tl['anomalies']:
        if a['kind'] == 'HEADING_BIAS':
            continue           # 전 구간짜리는 overview 로 봄
        W.append((a['kind'], a['t0'] - PAD, min(a['t1'], a['t0'] + 12) + PAD, f'[{a["sev"]}] {a["note"]}'))
    for e in tl['events']:
        if e['kind'] in KEY_EVENTS:
            W.append((e['kind'], e['t'] - PAD, e['t'] + PAD, e['msg']))
    W.append(('START', -3.0, 4.0, '출발 전후'))
    if tl['finish_t'] is not None:
        W.append(('FINISH', end - 3, end + 2, '완주 직전'))
    W.sort(key=lambda w: w[1])
    merged = []                  # 겹치는 구간은 한 장으로 (같은 사진 두 번 안 보게)
    for name, a, b, note in W:
        if merged and a <= merged[-1][2]:
            pn, pa, pb, pnote = merged[-1]
            merged[-1] = (pn if name in pn.split('+') else f'{pn}+{name}', pa, max(pb, b), f'{pnote} / {note}')
        else:
            merged.append((name, a, b, note))
    out = []
    for name, a, b, note in merged:
        step = DENSE
        while (b - a) / step + 1 > MAX_PER_SHEET:
            step *= 2
        out.append((name, a, b, step, note))
    return out


class Shore:
    name = 'shore'

    def __init__(self, video, go_at):
        self.video, self.go_at, self.dur = video, go_at, duration(video)

    def grab(self, t, out):
        vt = self.go_at + t
        if vt < 0 or vt > self.dur - 0.05:
            return False
        # 아이폰 4K HEVC 는 소프트웨어 디코딩이 느림 -> 맥이면 하드웨어 디코더 (프레임당 2.6초 -> 1.2초)
        hw = ['-hwaccel', 'videotoolbox'] if sys.platform == 'darwin' else []
        return run(['ffmpeg', '-v', 'error', '-y', *hw, '-ss', f'{vt:.2f}', '-i', self.video,
                    '-frames:v', '1', '-vf', label_vf(t), '-q:v', '4', out])


class Onboard:
    name = 'onboard'
    PAT = re.compile(r'(\d{2})(\d{2})(\d{2})_(\d{3})\.jpg$')

    def __init__(self, folder, go_sod):
        files = []
        for f in glob.glob(os.path.join(folder, '**', '*.jpg'), recursive=True):
            m = self.PAT.search(f)
            if m:
                s = int(m.group(1)) * 3600 + int(m.group(2)) * 60 + int(m.group(3)) + int(m.group(4)) / 1000
                files.append((s - go_sod, f))
        if not files:
            raise SystemExit(f'[오류] {folder} 에 HHMMSS_mmm.jpg 파일이 없음 (record_cam.py 출력 폴더인지 확인)')
        files.sort()
        self.ts = [x[0] for x in files]
        self.fs = [x[1] for x in files]
        print(f'배 카메라: {len(files)}장, 레이스 {self.ts[0]:+.1f} ~ {self.ts[-1]:+.1f}초')

    def grab(self, t, out):
        i = bisect.bisect_left(self.ts, t)
        best = min((j for j in (i - 1, i) if 0 <= j < len(self.ts)), key=lambda j: abs(self.ts[j] - t))
        if abs(self.ts[best] - t) > 0.6:
            return False        # 그 시각 프레임 없음 (녹화 끊김)
        return run(['ffmpeg', '-v', 'error', '-y', '-i', self.fs[best], '-vf', label_vf(t), '-q:v', '4', out])


def sheet(frames, out, cols=4):
    """프레임 여러 장 -> 격자 한 장"""
    if not frames:
        return False
    tmp = tempfile.mkdtemp()
    try:
        for i, f in enumerate(frames):
            shutil.copy(f, os.path.join(tmp, f'{i:03d}.jpg'))
        rows = (len(frames) + cols - 1) // cols
        return run(['ffmpeg', '-v', 'error', '-y', '-framerate', '1', '-i', os.path.join(tmp, '%03d.jpg'),
                    '-vf', f'scale={WIDTH // 2}:-2,tile={cols}x{rows}:padding=4:color=white',
                    '-frames:v', '1', '-q:v', '4', out])
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


def state_at(tl, t):
    st = tl['states']
    if not st:
        return None
    return min(st, key=lambda s: abs(s['t'] - t))


def state_line(s):
    if s is None:
        return '(로그 없음)'
    hdg = f'{s["hdg"]:.0f}°' if s['hdg'] is not None else '-'
    gps = '' if s['gps'] else ' GPS끊김'
    return f'속도 {s["spd"]:.2f} m/s, 선수 {hdg}, 명령 {s["fwd"]:+.2f}/{s["turn"]:+.2f}{gps} — {s["info"][:90]}'


def main():
    ap = argparse.ArgumentParser(description='영상 -> 레이스 시각 프레임/묶음 사진')
    ap.add_argument('run_dir')
    ap.add_argument('--video', help='육상 영상 파일')
    ap.add_argument('--go-at', help='육상 영상에서 출발 신호 시각 (23.4 또는 0:23.4)')
    ap.add_argument('--onboard', help='record_cam.py JPG 폴더')
    ap.add_argument('--every', type=float, default=EVERY)
    a = ap.parse_args()

    tl_path = os.path.join(a.run_dir, 'timeline.json')
    if not os.path.exists(tl_path):
        raise SystemExit('[오류] timeline.json 없음 -> 먼저 parse_log.py 실행')
    with open(tl_path, encoding='utf-8') as f:
        tl = json.load(f)
    if not shutil.which('ffmpeg'):
        raise SystemExit('[오류] ffmpeg 없음')

    srcs = []
    if a.video:
        if a.go_at is None:
            raise SystemExit('[오류] --video 에는 --go-at (영상 속 출발 신호 시각) 이 필요')
        srcs.append(Shore(a.video, parse_clock(a.go_at)))
    if a.onboard:
        srcs.append(Onboard(a.onboard, tl['go_sod']))
    if not srcs:
        raise SystemExit('[오류] --video 또는 --onboard 중 하나는 필요')

    end = (tl['finish_t'] if tl['finish_t'] is not None else tl['last_t']) + 3
    W = windows(tl)
    os.makedirs(os.path.join(a.run_dir, 'sheets'), exist_ok=True)
    idx = ['# 프레임 색인', '',
           f'출발 = 0초. 묶음 사진은 왼쪽 위→오른쪽 아래 순서, 각 칸 왼쪽 위에 레이스 시각.', '']
    cache = {}

    def get(src, t):
        key = (src.name, t)
        if key not in cache:
            d = os.path.join(a.run_dir, 'frames', src.name)
            os.makedirs(d, exist_ok=True)
            out = os.path.join(d, f't{t:+06.1f}s.jpg')
            cache[key] = out if (os.path.exists(out) or src.grab(t, out)) else None
        return cache[key]

    for src in srcs:
        ov = [f for f in (get(src, t) for t in frange(-2.0, end, a.every)) if f]
        ov_path = os.path.join(a.run_dir, 'sheets', f'overview_{src.name}.jpg')
        ok = sheet(ov, ov_path, cols=6)
        idx += [f'## 전체 흐름 ({src.name}, {a.every:.0f}초 간격)', '',
                f'- `sheets/overview_{src.name}.jpg` ({len(ov)}칸)' if ok else '- 만들지 못함 (영상 범위 밖?)', '']
        print(f'[{src.name}] 전체 흐름 {len(ov)}장')

    idx += ['## 이벤트 / 이상 구간', '']
    for k, (name, t0, t1, step, note) in enumerate(W, 1):
        idx.append(f'### {k}. {name}  {t0:+.1f} ~ {t1:+.1f}초 ({step}초 간격)')
        idx.append(f'- 내용: {note}')
        for src in srcs:
            fr = [f for f in (get(src, t) for t in frange(t0, t1, step)) if f]
            p = os.path.join('sheets', f'{k:02d}_{name}_{src.name}.jpg')
            if sheet(fr, os.path.join(a.run_dir, p)):
                idx.append(f'- `{p}` ({len(fr)}칸)')
            else:
                idx.append(f'- {src.name}: 이 구간 영상 없음')
        mid = (t0 + t1) / 2
        for t in (t0 + PAD, mid, t1 - PAD) if t1 - t0 > 2 * PAD else (mid,):
            idx.append(f'- 로그 {t:+.1f}초: {state_line(state_at(tl, t))}')
        idx.append('')
    with open(os.path.join(a.run_dir, 'frames_index.md'), 'w', encoding='utf-8') as f:
        f.write('\n'.join(idx) + '\n')
    print(f'구간 {len(W)}개 -> {os.path.join(a.run_dir, "frames_index.md")}')


if __name__ == '__main__':
    main()
