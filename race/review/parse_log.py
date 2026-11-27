#!/usr/bin/env python3
"""
레이스 로그 -> 타임라인 (영상 분석용)

입력 (Jetson 이 자동으로 남기는 것, race_run.py 도 올인원 main 을 쓰므로 똑같이 생김):
  ~/allinone_log_<MMDD_HHMMSS>.csv      0.1초마다: time,t,task,phase,sub,lat,lon,heading_deg,speed,fwd,turn,cam_obstacles,gps_ok,info
  ~/allinone_events_<MMDD_HHMMSS>.txt   이벤트만: "HH:MM:SS 메시지"

출력 (run 폴더에):
  timeline.json   출발 시각(하루 중 초), 이벤트(레이스 경과초), 로그로 찾은 이상 구간, 1초 간격 상태
  summary.md      사람이 / Claude 가 먼저 읽는 요약
  track.svg       궤적 + 웨이포인트 + 이벤트 위치

사용:
  python3 parse_log.py runs/1127_try1            # 폴더 안의 allinone_log_*.csv / allinone_events_*.txt 자동 탐색
  python3 parse_log.py runs/1127_try1 --csv a.csv --events b.txt

시간 기준: '레이스 경과초' = 출발 신호(엔터) 순간부터. 출발 시각은 CSV 에서 0.1초 정밀도로 찾는다
  (info 가 '출발 직진' 또는 '[구간' 으로 처음 바뀐 행). 못 찾으면 이벤트 파일의 '출발 신호' 줄(1초 정밀도).
"""
import argparse
import csv
import glob
import json
import math
import os
import re

# ---- 로그 기반 이상 탐지 기준 (현장에서 바꿔 가며 쓸 것) ----
STALL_SPD = 0.15        # m/s, 전진 명령 중인데 이보다 느리면 '멈춤'
STALL_FWD = 0.30        # 이 이상 전진 명령일 때만
STALL_MIN_SEC = 2.0     # 이 이상 이어져야 기록
DQ_CONTACT_SEC = 10.0   # 대회: 10초 이상 접촉 시 실격 (중간위치 도달 전)
OSC_WIN = 5.0           # 갈팡질팡: 이 창 안에서
OSC_FLIPS = 4           #   회전 부호가 이만큼 바뀌면
OSC_TURN = 0.15         #   (|turn| 이 이 이상인 것만 셈)
SAT_TURN = 0.44         # 회전 포화 (MAX_TURN 0.45)
SAT_MIN_SEC = 3.0
HDG_SPD = 0.6           # 이 속도 이상일 때만 선수각 vs 실제 진행방향 비교
HDG_WARN_DEG = 20.0     # 평균 차이가 이보다 크면 선수각 오프셋 의심
TIME_LIMIT = 300.0      # 5분
STATE_STEP = 0.2        # timeline.json 'states' 간격 (초)

EVENT_RULES = [         # (정규식, 종류) - 위에서부터 먼저 맞는 것
    (r'카메라 빨간 물체', 'CAM_RED'),      # race_run: '카메라 빨간 물체 발견 #N (2.4 m, +12도)' (11/28 전은 '감지' 1회만)
    (r'출발 신호', 'GO'),
    (r'\[출발\] 직진 끝', 'PRE_DONE'),
    (r'\[출발\] 웨이포인트 없음', 'GO_REFUSED'),
    (r'완주', 'FINISH'),
    (r'중간점 \d+ 도달', 'WAYPOINT'),
    (r'최종점 \d+ 도달', 'FINAL'),
    (r'걸림 복구 끝', 'STUCK_END'),
    (r'걸림 감지', 'STUCK'),
    (r'조심 모드 끝', 'CAUTIOUS_END'),
    (r'2단계', 'CAUTIOUS_L2'),
    (r'조심', 'CAUTIOUS'),
    (r'가로지르는 배 위험 해소', 'CROSSING_END'),
    (r'가로지르는 배', 'CROSSING'),
    (r'상대 배 감지', 'RIVAL'),
    (r'GPS', 'GPS'),
    (r'경고', 'WARN'),
]
TAG_RE = re.compile(r'\[구간 (\d+)/(\d+) (\d+)초\]')
WP_RE = re.compile(r'(중간|최종)점 (\d+): ([\d.\-]+), ([\d.\-]+)')


def sod(hms):
    """'HH:MM:SS(.ff)' -> 하루 중 초"""
    h, m, s = hms.strip().split(':')
    return int(h) * 3600 + int(m) * 60 + float(s)


def fmt_t(x):
    return f'{x:+.1f}s'


def classify(msg):
    for pat, kind in EVENT_RULES:
        if re.search(pat, msg):
            return kind
    return 'INFO'


def find_inputs(run_dir, csv_path, ev_path):
    def newest(pat):
        c = sorted(glob.glob(os.path.join(run_dir, pat)))
        return c[-1] if c else None
    return csv_path or newest('allinone_log_*.csv'), ev_path or newest('allinone_events_*.txt')


def read_csv(path):
    rows = []
    with open(path, newline='', encoding='utf-8', errors='replace') as f:
        # 전원이 끊기면 파일 안에 NUL 바이트가 남는다 -> 지우고 읽음
        for r in csv.DictReader(line.replace('\0', '') for line in f):
            try:
                rows.append({
                    'sod': sod(r['time']), 'lat': float(r['lat'] or 0), 'lon': float(r['lon'] or 0),
                    'hdg': float(r['heading_deg']) if r['heading_deg'] not in ('', 'nan') else None,
                    'spd': float(r['speed'] or 0), 'fwd': float(r['fwd'] or 0), 'turn': float(r['turn'] or 0),
                    'gps': r.get('gps_ok', '1') == '1', 'info': r.get('info', '') or '',
                    'cam': int(float(r.get('cam_obstacles') or 0)),   # 그 순간 카메라 장애물 점 수
                })
            except (KeyError, ValueError, AttributeError):
                continue           # 깨진 줄 (전원 끊김 등) 은 건너뜀
    if not rows:
        raise SystemExit(f'[오류] {path} 에 읽을 수 있는 행이 없음')
    return rows


def read_events(path):
    out = []
    if not path:
        return out
    with open(path, encoding='utf-8', errors='replace') as f:
        for line in f:
            line = line.rstrip('\n')
            m = re.match(r'(\d\d:\d\d:\d\d(?:\.\d+)?) (.*)', line)
            if m:
                out.append((sod(m.group(1)), m.group(2)))
    return out


def find_go(rows, events):
    """출발 순간 (하루 중 초). CSV 우선 (0.1초), 없으면 이벤트 (1초)."""
    for r in rows:
        if r['info'].startswith('출발 직진') or '[구간' in r['info']:
            return r['sod'], 'csv'
    for t, msg in events:
        if '출발 신호' in msg:
            return t, 'events'
    return None, None


def spans(rows, cond, min_sec):
    """cond 가 이어지는 구간 [(t0, t1)] (레이스 경과초)"""
    out, t0, last = [], None, None
    for r in rows:
        if cond(r):
            if t0 is None:
                t0 = r['t']
            last = r['t']
        else:
            if t0 is not None and last - t0 >= min_sec:
                out.append((t0, last))
            t0 = None
    if t0 is not None and last - t0 >= min_sec:
        out.append((t0, last))
    return out


def local_xy(lat0, lon0):
    m_lon = 111320.0 * math.cos(math.radians(lat0))

    def f(lat, lon):
        return (lon - lon0) * m_lon, (lat - lat0) * 111320.0
    return f


def detect(rows, finish_t):
    """로그만 보고 찾은 이상 구간"""
    race = [r for r in rows if 0 <= r['t'] <= (finish_t if finish_t is not None else 1e9)]
    found = []
    if not race:
        return found
    for a, b in spans(race, lambda r: r['fwd'] >= STALL_FWD and r['spd'] < STALL_SPD, STALL_MIN_SEC):
        d = b - a
        sev = 'DQ위험' if d >= DQ_CONTACT_SEC - 2 else ('높음' if d >= 5 else '중간')
        found.append({'kind': 'STALL', 't0': a, 't1': b, 'sev': sev,
                      'note': f'전진 명령 중 {d:.1f}초 거의 정지 -> 부표 접촉/걸림 의심 (10초 접촉 = 실격)'})
    for a, b in spans(race, lambda r: not r['gps'], 0.5):
        found.append({'kind': 'GPS_LOSS', 't0': a, 't1': b, 'sev': '높음' if b - a > 2 else '중간',
                      'note': f'GPS 끊김 {b - a:.1f}초'})
    for a, b in spans(race, lambda r: abs(r['turn']) >= SAT_TURN, SAT_MIN_SEC):
        found.append({'kind': 'TURN_SAT', 't0': a, 't1': b, 'sev': '중간',
                      'note': f'최대 회전 {b - a:.1f}초 지속 -> 코너 오버슈트 / 큰 우회 의심'})
    # 갈팡질팡: 창 안 회전 부호 변화 수
    flips, prev = [], 0
    for r in race:
        s = 0 if abs(r['turn']) < OSC_TURN else (1 if r['turn'] > 0 else -1)
        if s and prev and s != prev:
            flips.append(r['t'])
        if s:
            prev = s
    i, last_end = 0, -1e9
    for j, t in enumerate(flips):
        while flips[i] < t - OSC_WIN:
            i += 1
        if j - i + 1 >= OSC_FLIPS and flips[i] > last_end:
            found.append({'kind': 'OSCILLATION', 't0': flips[i], 't1': t, 'sev': '중간',
                          'note': f'{t - flips[i]:.1f}초 동안 좌우 회전 {j - i + 1}번 번갈아 -> 갈팡질팡'})
            last_end = t
    # 부정출발: 출발 전 전진 명령
    pre = [r for r in rows if r['t'] < -0.3 and r['fwd'] > 0.05]
    if pre:
        found.append({'kind': 'FALSE_START', 't0': pre[0]['t'], 't1': pre[-1]['t'], 'sev': '높음',
                      'note': '출발 신호 전에 전진 명령이 나감'})
    # 선수각 vs 실제 진행방향 (0.5초 뒤 위치로 진행방향 계산)
    pts = [r for r in race if r['gps'] and r['lat'] and r['hdg'] is not None]
    if len(pts) > 20:
        xy = local_xy(pts[0]['lat'], pts[0]['lon'])
        diffs = []
        for p, q in zip(pts[:-5], pts[5:]):
            if p['spd'] < HDG_SPD or abs(p['turn']) > 0.15:
                continue
            (x0, y0), (x1, y1) = xy(p['lat'], p['lon']), xy(q['lat'], q['lon'])
            if math.hypot(x1 - x0, y1 - y0) < 0.3:
                continue
            cog = math.degrees(math.atan2(x1 - x0, y1 - y0)) % 360
            diffs.append(((cog - p['hdg'] + 180) % 360) - 180)
        if len(diffs) >= 10:
            mean = sum(diffs) / len(diffs)
            if abs(mean) > HDG_WARN_DEG:
                found.append({'kind': 'HEADING_BIAS', 't0': 0.0, 't1': race[-1]['t'], 'sev': '높음',
                              'note': f'직진 중 실제 진행방향이 선수각보다 평균 {mean:+.0f}° -> '
                                      f'heading_offset / 조류 의심 ({len(diffs)}개 표본)'})
    found.sort(key=lambda a: a['t0'])
    return found


def track_svg(rows, wps, marks, path):
    pts = [r for r in rows if r['gps'] and r['lat'] and r['t'] >= -2]
    if len(pts) < 2:
        return False
    xy = local_xy(pts[0]['lat'], pts[0]['lon'])
    P = [xy(r['lat'], r['lon']) for r in pts]
    W = [xy(a, b) for a, b in wps]
    allx = [p[0] for p in P + W]
    ally = [p[1] for p in P + W]
    x0, x1, y0, y1 = min(allx) - 3, max(allx) + 3, min(ally) - 3, max(ally) + 3
    s = 700.0 / max(x1 - x0, y1 - y0, 1)

    def sx(p):
        return (p[0] - x0) * s, (y1 - p[1]) * s
    w, h = (x1 - x0) * s, (y1 - y0) * s
    o = [f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {w:.0f} {h + 30:.0f}" '
         f'font-family="sans-serif" font-size="12">',
         '<rect width="100%" height="100%" fill="#fff"/>',
         '<polyline fill="none" stroke="#2563eb" stroke-width="2" points="'
         + ' '.join('%.1f,%.1f' % sx(p) for p in P) + '"/>']
    for i, p in enumerate(W):
        cx, cy = sx(p)
        o.append(f'<circle cx="{cx:.1f}" cy="{cy:.1f}" r="{2.0 * s:.1f}" fill="none" stroke="#16a34a" stroke-dasharray="4"/>')
        o.append(f'<text x="{cx:.1f}" y="{cy:.1f}" fill="#16a34a">WP{i + 1}</text>')
    for t, label, color in marks:
        r = min(pts, key=lambda r: abs(r['t'] - t))
        cx, cy = sx(xy(r['lat'], r['lon']))
        o.append(f'<circle cx="{cx:.1f}" cy="{cy:.1f}" r="5" fill="{color}"/>')
        o.append(f'<text x="{cx + 7:.1f}" y="{cy:.1f}" fill="{color}">{label} {t:+.0f}s</text>')
    cx, cy = sx(P[0])
    o.append(f'<text x="{cx:.1f}" y="{cy:.1f}" font-weight="bold">출발</text>')
    o.append(f'<text x="8" y="{h + 20:.0f}" fill="#555">1 m = {s:.1f}px · 파랑=궤적 · 초록 점선=웨이포인트 반경 2 m</text></svg>')
    with open(path, 'w', encoding='utf-8') as f:
        f.write('\n'.join(o))
    return True


def build(run_dir, csv_path=None, ev_path=None):
    csv_path, ev_path = find_inputs(run_dir, csv_path, ev_path)
    if not csv_path:
        raise SystemExit(f'[오류] {run_dir} 에 allinone_log_*.csv 가 없음 (Jetson 홈에서 복사해 올 것)')
    rows = read_csv(csv_path)
    events = read_events(ev_path)
    go, go_src = find_go(rows, events)
    if go is None:
        raise SystemExit('[오류] 출발 순간을 못 찾음 (이 판은 출발 안 했거나 로그가 잘림)')
    for r in rows:
        r['t'] = round(r['sod'] - go, 2)

    wps, evs = [], []
    for t, msg in events:
        m = WP_RE.search(msg)
        if m and '도달' not in msg:
            wps.append((float(m.group(3)), float(m.group(4))))
            continue
        # 이벤트 파일은 1초 단위. 메시지 안 '- 47.3초' / '[구간 n/N 47초]' 가 있으면 그걸 우선
        race_t = round(t - go, 1)
        m2 = re.search(r'- ([\d.]+)초', msg) or re.search(r'완주 ([\d.]+)초', msg)
        tag = TAG_RE.search(msg)
        if m2:
            race_t = float(m2.group(1))
        elif tag and abs(float(tag.group(3)) - race_t) < 2:
            race_t = max(race_t, float(tag.group(3)))
        evs.append({'t': race_t, 'kind': classify(msg), 'msg': msg})
    finish = next((e['t'] for e in evs if e['kind'] == 'FINISH'), None)
    last_t = rows[-1]['t']
    anomalies = detect(rows, finish)

    # 0.2초 간격 상태 (프레임 색인 + 리뷰 앱 실시간 표시용)
    states, nxt = [], -10
    for r in rows:
        if r['t'] >= nxt:
            states.append({k: r[k] for k in ('t', 'lat', 'lon', 'hdg', 'spd', 'fwd', 'turn', 'gps', 'info', 'cam')})
            nxt = round(r['t'] + STATE_STEP - 0.05, 2)

    # 카메라: 빨간 물체 발견 이벤트(race_run) + CSV cam_obstacles 가 0 보다 큰 구간
    end = finish if finish is not None else last_t
    cam_evs = [e for e in evs if e['kind'] == 'CAM_RED']
    cam = {'n_found': len(cam_evs),
           'spans': [(a, b) for a, b in spans([r for r in rows if 0 <= r['t'] <= end], lambda r: r['cam'] > 0, 0.0)],
           'max_pts': max((r['cam'] for r in rows), default=0)}

    tl = {'go_sod': go, 'go_source': go_src, 'csv': os.path.basename(csv_path),
          'events_file': os.path.basename(ev_path) if ev_path else None,
          'finish_t': finish, 'last_t': last_t, 'waypoints': wps,
          'events': evs, 'anomalies': anomalies, 'states': states, 'cam': cam}
    with open(os.path.join(run_dir, 'timeline.json'), 'w', encoding='utf-8') as f:
        json.dump(tl, f, ensure_ascii=False, indent=1)

    colors = {'STALL': '#dc2626', 'GPS_LOSS': '#9333ea', 'TURN_SAT': '#ea580c', 'OSCILLATION': '#ca8a04'}
    marks = [(a['t0'], a['kind'], colors[a['kind']]) for a in anomalies if a['kind'] in colors]
    marks += [(e['t'], e['kind'], '#0f766e') for e in evs if e['kind'] in ('WAYPOINT', 'FINAL', 'STUCK', 'CAUTIOUS')]
    marks += [(e['t'], 'CAM', '#e11d48') for e in cam_evs]
    has_svg = track_svg(rows, wps, marks, os.path.join(run_dir, 'track.svg'))

    hh, mm, ss = int(go // 3600), int(go % 3600 // 60), go % 60
    L = [f'# 주행 요약 — {os.path.basename(os.path.abspath(run_dir))}', '',
         f'- 출발: {hh:02d}:{mm:02d}:{ss:05.2f} (Jetson 시계, 기준={go_src})',
         '- 결과: ' + (f'완주 {finish:.1f}초 (남은 {TIME_LIMIT - finish:.0f}초)' if finish is not None
                     else f'완주 기록 없음 — 로그 마지막 {last_t:.1f}초'),
         f'- 웨이포인트 {len(wps)}개 / 이벤트 {len(evs)}개 / 로그 기반 이상 {len(anomalies)}개',
         f'- 궤적 그림: {"track.svg" if has_svg else "없음 (GPS 없음)"}', '',
         '## 구간 기록', '']
    legs = [e for e in evs if e['kind'] in ('WAYPOINT', 'FINAL')]
    prev = 0.0
    for e in legs:
        L.append(f'- {e["msg"].split("]")[-1].strip()}  (구간 소요 {e["t"] - prev:.1f}초)')
        prev = e['t']
    if not legs:
        L.append('- 도달한 점 없음')
    L += ['', '## 카메라 빨간 물체 (튜브·벽)', '',
          f'- 발견 {len(cam_evs)}회' + ('' if cam_evs else
                                     ' — race_run 이 카메라 탐지를 한 번도 안 씀 (camera_node 꺼짐 / 주황을 빨강으로 못 잡음 / 11/28 전 코드면 1회만 기록)')]
    for e in cam_evs:
        L.append(f'- {fmt_t(e["t"])} {e["msg"].split("]")[-1].strip()}')
    if cam['spans']:
        L.append(f'- CSV 카메라 장애물 보인 구간 {len(cam["spans"])}개 (최대 {cam["max_pts"]}점): '
                 + ', '.join(f'{fmt_t(a)}~{fmt_t(b)}' for a, b in cam['spans'][:12]))
    L += ['', '## 로그로 찾은 이상 구간 (영상으로 확인할 곳)', '']
    for a in anomalies:
        L.append(f'- **{a["kind"]}** [{a["sev"]}] {fmt_t(a["t0"])} ~ {fmt_t(a["t1"])}: {a["note"]}')
    if not anomalies:
        L.append('- 없음')
    L += ['', '## 이벤트', '']
    for e in evs:
        L.append(f'- {fmt_t(e["t"])} `{e["kind"]}` {e["msg"]}')
    with open(os.path.join(run_dir, 'summary.md'), 'w', encoding='utf-8') as f:
        f.write('\n'.join(L) + '\n')
    return tl


def main():
    ap = argparse.ArgumentParser(description='레이스 로그 -> 타임라인/요약')
    ap.add_argument('run_dir')
    ap.add_argument('--csv')
    ap.add_argument('--events')
    a = ap.parse_args()
    tl = build(a.run_dir, a.csv, a.events)
    print(f'출발 기준 {tl["go_source"]} / 이벤트 {len(tl["events"])} / 이상 {len(tl["anomalies"])} '
          f'-> {os.path.join(a.run_dir, "summary.md")}')


if __name__ == '__main__':
    main()
