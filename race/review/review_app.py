#!/usr/bin/env python3
"""
주행 리뷰 앱 - 브라우저에서 http://localhost:8770
    python3 race/review/review_app.py [--port 8770]

할 수 있는 것:
  - 영상·로그 파일을 끌어다 놓으면 videos/ · logs/ 에 저장 -> 영상마다 해당 판 로그를 자동으로 찾아 '판 만들기'
  - 판 화면: 영상 + 레이스 시간축(이벤트/이상 구간 표시) + 그 순간 로그 상태 + 지도 + 배 카메라 사진
  - '지금이 출발 순간' 버튼으로 영상 싱크 확정, 문제 장면에 유형 태그(A1~H1) 달기, 현장 메모
  - '분석 사진 만들기'(extract.py) / 'Claude로 리포트 만들기'(claude CLI, 있을 때만)

로컬 전용 (127.0.0.1). 외부로 아무것도 보내지 않는다 (Claude 리포트 버튼을 누를 때만 claude CLI 가 동작).
"""
import argparse
import glob
import json
import os
import re
import shutil
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, unquote, urlparse

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, '..', '..'))       # 프로젝트 폴더 (Claude 실행 위치)
sys.path.insert(0, HERE)
import match as mt  # noqa: E402
import parse_log  # noqa: E402
import pull_jetson  # noqa: E402

DIRS = {'video': os.path.join(HERE, 'videos'), 'log': os.path.join(HERE, 'logs'), 'run': os.path.join(HERE, 'runs')}
SETTINGS = os.path.join(HERE, 'settings.json')
VIDEO_EXT = ('.mp4', '.mov', '.m4v', '.avi', '.mkv')
LOG_EXT = ('.csv', '.txt')
NAME_OK = re.compile(r'^[\w\-. ()가-힣]+$')
CAM_RE = re.compile(r'(\d{2})(\d{2})(\d{2})_(\d{3})\.jpg$')
MIME = {'.mp4': 'video/mp4', '.mov': 'video/quicktime', '.m4v': 'video/mp4', '.mkv': 'video/x-matroska',
        '.avi': 'video/x-msvideo', '.jpg': 'image/jpeg', '.jpeg': 'image/jpeg', '.png': 'image/png',
        '.svg': 'image/svg+xml', '.json': 'application/json', '.md': 'text/markdown; charset=utf-8',
        '.txt': 'text/plain; charset=utf-8', '.html': 'text/html; charset=utf-8'}
JOBS = {}                       # (run, kind) -> {'state': running|done|error, 'msg', 't'}
LOCK = threading.Lock()
CODES = [('A1', '출발 늦음'), ('A2', '부정출발'), ('B1', '부표 접촉·걸림'), ('B2', '걸림 복구 반복'),
         ('B3', '너무 일찍 회피'), ('C1', '코너 오버슈트'), ('C2', '도달 판정 실패'), ('C3', '갈팡질팡'),
         ('C4', '직선에서 느림'), ('D1', '엉뚱한 방향 직진'), ('D2', 'GPS 끊김'), ('E1', '상대 배 충돌·근접'),
         ('E2', '과한 양보'), ('F1', '경계 밖 이탈'), ('H1', '하드웨어·전원'), ('OK', '잘한 장면')]


def load_json(path, default):
    try:
        with open(path, encoding='utf-8') as f:
            return json.load(f)
    except (OSError, ValueError):
        return default


def save_json(path, obj):
    tmp = path + '.tmp'
    with open(tmp, 'w', encoding='utf-8') as f:
        json.dump(obj, f, ensure_ascii=False, indent=1)
    os.replace(tmp, path)


def settings():
    return load_json(SETTINGS, {'offset': 0.0})


def safe_name(name):
    name = os.path.basename(unquote(name or '')).strip()
    if not name or name.startswith('.') or not NAME_OK.match(name):
        return None
    return name


def run_dir(name):
    name = safe_name(name)
    if not name:
        return None
    d = os.path.join(DIRS['run'], name)
    return d if os.path.isdir(d) else None


def hms(sod):
    return f'{int(sod // 3600):02d}:{int(sod % 3600 // 60):02d}:{sod % 60:04.1f}'


def read_text(path):
    if not os.path.exists(path):
        return None
    with open(path, encoding='utf-8', errors='replace') as f:
        return f.read()


# ---------------- 받은 파일함 ----------------
def inbox():
    off = settings().get('offset', 0.0)
    runs = mt.runs_in(DIRS['log'])
    used = {}
    for p in glob.glob(os.path.join(DIRS['run'], '*', 'match.json')):
        m = load_json(p, {})
        if m.get('video'):
            used[os.path.realpath(m['video'])] = os.path.basename(os.path.dirname(p))
    vids = []
    for p in sorted(glob.glob(os.path.join(DIRS['video'], '*'))):
        if not p.lower().endswith(VIDEO_EXT):
            continue
        r = mt.match(p, runs, off)
        item = {'name': os.path.basename(p), 'size_mb': round(os.path.getsize(p) / 1e6, 1),
                'run': used.get(os.path.realpath(p)), 'ok': r['ok']}
        if r['ok']:
            item.update(csv=os.path.basename(r['csv']), go_at=r['go_at'], basis=r['basis'],
                        video_start=r['video_start'], dur=r['dur'], others=r['others'])
        else:
            item['why'] = r['why']
        vids.append(item)
    logs = [{'csv': os.path.basename(c), 'go': hms(g), 'has_events': bool(e)} for c, e, _, g in runs]
    cams = sorted(os.path.basename(d) for d in glob.glob(os.path.join(DIRS['log'], '**', 'race_cam', '*'), recursive=True))
    return {'videos': vids, 'logs': logs, 'cams': cams, 'offset': off}


def create_run(video_name):
    name = safe_name(video_name)
    p = os.path.join(DIRS['video'], name or '')
    if not name or not os.path.isfile(p):
        return None, '영상이 없음'
    r = mt.match(p, mt.runs_in(DIRS['log']), settings().get('offset', 0.0))
    if not r['ok']:
        return None, r['why']
    d, _ = mt.setup(r, DIRS['log'], DIRS['run'])
    try:
        parse_log.build(d)
    except SystemExit as ex:
        return None, str(ex)
    return os.path.basename(d), None


# ---------------- 판 ----------------
def video_of(d):
    for f in sorted(os.listdir(d)):
        if f.startswith('shore') and f.lower().endswith(VIDEO_EXT) and os.path.exists(os.path.join(d, f)):
            return f
    return None


def run_list():
    out = []
    for d in sorted(glob.glob(os.path.join(DIRS['run'], '*')), reverse=True):
        if not os.path.isdir(d):
            continue
        tl = load_json(os.path.join(d, 'timeline.json'), None) or {}
        an = tl.get('anomalies', [])
        out.append({'name': os.path.basename(d), 'finish_t': tl.get('finish_t'), 'last_t': tl.get('last_t'),
                    'go': hms(tl['go_sod']) if 'go_sod' in tl else None,
                    'n_anom': len(an), 'dq': sum(1 for a in an if a['sev'] == 'DQ위험'),
                    'n_cam': (tl.get('cam') or {}).get('n_found'),          # None = 예전에 만든 판 (다시 만들기 필요)
                    'n_tags': len(load_json(os.path.join(d, 'annotations.json'), [])),
                    'report': os.path.exists(os.path.join(d, 'report.md')),
                    'video': bool(video_of(d)), 'cam': os.path.exists(os.path.join(d, 'cam'))})
    return out


def cam_frames(d, go_sod):
    """배 카메라 사진 [(레이스 t, 판 폴더 기준 경로)]"""
    cam = os.path.join(d, 'cam')
    if not os.path.exists(cam):
        return []
    out = []
    for f in glob.glob(os.path.join(cam, '**', '*.jpg'), recursive=True):
        m = CAM_RE.search(f)
        if m:
            s = int(m.group(1)) * 3600 + int(m.group(2)) * 60 + int(m.group(3)) + int(m.group(4)) / 1000
            out.append((round(s - go_sod, 3), os.path.relpath(f, d)))
    out.sort()
    return out


def run_info(name):
    d = run_dir(name)
    if not d:
        return None
    tl_path = os.path.join(d, 'timeline.json')
    if not os.path.exists(tl_path):
        parse_log.build(d)
    tl = load_json(tl_path, {})
    m = load_json(os.path.join(d, 'match.json'), {})
    sheets = sorted(os.path.relpath(p, d) for p in glob.glob(os.path.join(d, 'sheets', '*.jpg')))
    with LOCK:
        jobs = {k[1]: dict(v) for k, v in JOBS.items() if k[0] == name}
    return {'name': name, 'timeline': tl, 'go_at': m.get('go_at'), 'go_at_basis': m.get('basis'),
            'go_at_confirmed': m.get('go_at_confirmed', False), 'video': video_of(d),
            'cam': cam_frames(d, tl.get('go_sod', 0)),
            'annotations': load_json(os.path.join(d, 'annotations.json'), []),
            'notes': read_text(os.path.join(d, 'notes.md')) or '',
            'report': read_text(os.path.join(d, 'report.md')),
            'sheets': sheets, 'codes': CODES, 'claude': bool(shutil.which('claude')), 'jobs': jobs,
            'lidar': bool(obs_file(d))}


def obs_file(d):
    """판 폴더의 race_run 장애물 스냅샷 (링크가 없으면 로그 옆에서 찾음 - 11/28 전에 만든 판)"""
    for p in glob.glob(os.path.join(d, 'allinone_obs_*.jsonl')):
        if os.path.exists(p):
            return p
    for c in glob.glob(os.path.join(d, 'allinone_log_*.csv')):
        p = mt.obs_of(c)
        if p:
            return p
    return None


def lidar_data(name):
    """라이다 화면용: 스냅샷을 레이스 시각(t)으로 바꿔서. 출발 5초 전 ~ 로그 끝."""
    d = run_dir(name)
    p = obs_file(d) if d else None
    if not p:
        return None
    go = load_json(os.path.join(d, 'timeline.json'), {}).get('go_sod')
    if go is None:
        return None
    out = []
    with open(p, encoding='utf-8', errors='replace') as f:
        for line in f:
            try:
                r = json.loads(line.replace('\0', ''))
                t = round(parse_log.sod(r['ts']) - go, 2)
            except (ValueError, KeyError, TypeError):
                continue                               # 전원 끊김으로 잘린 마지막 줄 등
            if t < -5:
                continue
            out.append({'t': t, 'psi': r.get('psi'), 'cmd': r.get('cmd'), 'scan': r.get('scan') or [],
                        'cam': r.get('cam') or [], 'trk': r.get('trk') or []})
    nb = len(out[0]['scan']) if out else 180
    return {'bin_deg': 360 / nb if nb else 2, 'recs': out}


def set_go_at(name, go_at):
    d = run_dir(name)
    m = load_json(os.path.join(d, 'match.json'), {})
    m.update(go_at=round(float(go_at), 2), go_at_confirmed=True)
    save_json(os.path.join(d, 'match.json'), m)


# ---------------- 백그라운드 작업 ----------------
def start_job(name, kind, cmd, cwd, log_path):
    key = (name, kind)
    with LOCK:
        if JOBS.get(key, {}).get('state') == 'running':
            return False
        JOBS[key] = {'state': 'running', 'msg': '진행 중', 't': time.time()}

    def work():
        with open(log_path, 'w', encoding='utf-8') as lf:
            try:
                r = subprocess.run(cmd, cwd=cwd, stdout=lf, stderr=subprocess.STDOUT, text=True, timeout=1800)
                ok = r.returncode == 0
            except Exception as ex:                       # 작업 실패가 서버를 죽이지 않게
                lf.write(f'\n[오류] {ex}\n')
                ok = False
        tail = (read_text(log_path) or '')[-400:].strip()
        with LOCK:
            JOBS[key] = {'state': 'done' if ok else 'error', 'msg': tail or ('완료' if ok else '실패'), 't': time.time()}
    threading.Thread(target=work, daemon=True).start()
    return True


def prepare(name):
    d = run_dir(name)
    m = load_json(os.path.join(d, 'match.json'), {})
    cmd = [sys.executable, os.path.join(HERE, 'extract.py'), d]
    v = video_of(d)
    if v and m.get('go_at') is not None:
        cmd += ['--video', os.path.join(d, v), f'--go-at={m["go_at"]}']          # '=' 로 붙여야 음수(-1.1)도 값으로 읽힘
    if os.path.exists(os.path.join(d, 'cam')):
        cmd += ['--onboard', os.path.join(d, 'cam')]
    if len(cmd) == 3:
        return False, '영상도 배 카메라도 없음'
    return start_job(name, 'prepare', cmd, HERE, os.path.join(d, 'prepare_log.txt')), None


def claude_prompt(name):
    rel = os.path.relpath(run_dir(name), ROOT)
    return (f'{rel} 판을 .claude/skills/race-review/SKILL.md 절차대로 분석해서 {rel}/report.md 를 써줘. '
            f'영상 속 출발 시각은 match.json 의 go_at 으로 이미 확정됐고 sheets/ 사진도 이미 만들어져 있으니 '
            f'parse_log/extract 는 다시 돌리지 마. annotations.json(사람이 단 유형 태그)과 notes.md(현장 메모)를 '
            f'가장 강한 근거로 쓰고, race_run.py 는 고치지 마.')


def analyze(name):
    if not shutil.which('claude'):
        return False, 'claude CLI 없음 -> 프롬프트 복사해서 Claude Code 에 붙여넣기'
    d = run_dir(name)
    if not glob.glob(os.path.join(d, 'sheets', '*.jpg')):
        return False, '먼저 "분석 사진 만들기"'
    cmd = ['claude', '-p', claude_prompt(name), '--permission-mode', 'acceptEdits',
           '--allowedTools', 'Read', 'Glob', 'Grep', 'Write', 'Edit', 'Bash(python3:*)', 'Bash(ffmpeg:*)', 'Bash(ls:*)']
    return start_job(name, 'analyze', cmd, ROOT, os.path.join(d, 'claude_log.txt')), None


# ---------------- Jetson 에서 가져오기 ----------------
PULL_KEY = ('_jetson', 'pull')


def pull_log_path():
    return os.path.join(DIRS['log'], 'pull_log.txt')


def start_pull(host):
    try:
        pull_jetson.check_host(host)
    except SystemExit as ex:
        return False, str(ex)
    s = settings()
    s['jetson'] = host
    save_json(SETTINGS, s)
    os.makedirs(DIRS['log'], exist_ok=True)
    cmd = [sys.executable, os.path.join(HERE, 'pull_jetson.py'), host, '--dest', DIRS['log']]
    return start_job(*PULL_KEY, cmd, HERE, pull_log_path()), None


def pull_status():
    with LOCK:
        job = dict(JOBS.get(PULL_KEY, {}))
    return {'host': settings().get('jetson', ''), 'state': job.get('state'),
            'log': (read_text(pull_log_path()) or '')[-1500:] if job else ''}


# ---------------- HTTP ----------------
class H(BaseHTTPRequestHandler):
    protocol_version = 'HTTP/1.1'

    def log_message(self, *a):
        pass

    def _send(self, code, body, ctype='application/json; charset=utf-8'):
        if isinstance(body, (dict, list)):
            body = json.dumps(body, ensure_ascii=False).encode()
        elif isinstance(body, str):
            body = body.encode()
        self.send_response(code)
        self.send_header('Content-Type', ctype)
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        self.wfile.write(body)

    def _err(self, msg, code=400):
        self._send(code, {'ok': False, 'error': msg})

    def _body(self):
        n = int(self.headers.get('Content-Length') or 0)
        if n > 1_000_000:
            return None
        try:
            return json.loads(self.rfile.read(n) or b'{}')
        except ValueError:
            return None

    def _file(self, path):
        """Range 지원 (영상 탐색에 필요)"""
        size = os.path.getsize(path)
        ctype = MIME.get(os.path.splitext(path)[1].lower(), 'application/octet-stream')
        start, end = 0, size - 1
        m = re.match(r'bytes=(\d*)-(\d*)', self.headers.get('Range') or '')
        if m and (m.group(1) or m.group(2)):
            if m.group(1):
                start = int(m.group(1))
                end = min(int(m.group(2)) if m.group(2) else size - 1, size - 1)
            else:
                start = max(0, size - int(m.group(2)))
            if start > end:
                self.send_response(416)
                self.send_header('Content-Range', f'bytes */{size}')
                self.send_header('Content-Length', '0')
                self.end_headers()
                return
            self.send_response(206)
            self.send_header('Content-Range', f'bytes {start}-{end}/{size}')
        else:
            self.send_response(200)
        self.send_header('Content-Type', ctype)
        self.send_header('Accept-Ranges', 'bytes')
        self.send_header('Content-Length', str(end - start + 1))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        with open(path, 'rb') as f:
            f.seek(start)
            left = end - start + 1
            try:
                while left > 0:
                    chunk = f.read(min(1 << 20, left))
                    if not chunk:
                        break
                    self.wfile.write(chunk)
                    left -= len(chunk)
            except (BrokenPipeError, ConnectionResetError):
                pass                  # 브라우저가 탐색하며 끊는 건 정상

    def do_GET(self):
        p = urlparse(self.path).path
        if p in ('/', '/index.html'):
            with open(os.path.join(HERE, 'review_app.html'), 'rb') as f:
                return self._send(200, f.read(), 'text/html; charset=utf-8')
        if p == '/api/inbox':
            return self._send(200, inbox())
        if p == '/api/runs':
            return self._send(200, run_list())
        if p == '/api/pull':
            return self._send(200, pull_status())
        m = re.match(r'^/api/run/([^/]+)$', p)
        if m:
            info = run_info(unquote(m.group(1)))
            return self._send(200, info) if info else self._err('판 없음', 404)
        m = re.match(r'^/api/run/([^/]+)/lidar$', p)
        if m:
            data = lidar_data(unquote(m.group(1)))
            return self._send(200, data) if data else self._err('라이다 기록 없음 (11/28 이후 race_run 판부터)', 404)
        m = re.match(r'^/api/run/([^/]+)/prompt$', p)
        if m and run_dir(unquote(m.group(1))):
            return self._send(200, {'prompt': claude_prompt(unquote(m.group(1)))})
        m = re.match(r'^/media/([^/]+)/(.+)$', p)
        if m:
            d = run_dir(unquote(m.group(1)))
            rel = os.path.normpath(unquote(m.group(2)))
            if not d or rel.startswith('..') or os.path.isabs(rel):
                return self._err('경로 거부', 403)
            f = os.path.join(d, rel)          # 판 폴더 안의 링크(영상/배카메라)만 따라감
            if not os.path.isfile(f):
                return self._err('파일 없음', 404)
            return self._file(f)
        self._err('없음', 404)

    def do_PUT(self):
        u = urlparse(self.path)
        q = {k: v[0] for k, v in parse_qs(u.query).items()}
        if u.path != '/api/upload':
            return self._err('없음', 404)
        name = safe_name(q.get('name'))
        if not name:
            return self._err('파일 이름이 이상함 (한글/영문/숫자/-_. 만)')
        low = name.lower()
        kind = 'video' if low.endswith(VIDEO_EXT) else ('log' if low.endswith(LOG_EXT) else None)
        if not kind:
            return self._err('영상(mp4/mov) 또는 로그(csv/txt)만')
        if kind == 'log' and not re.match(r'allinone_(log|events)_\d{4}_\d{6}\.(csv|txt)$', name):
            return self._err('로그 파일 이름은 allinone_log_MMDD_HHMMSS.csv / allinone_events_...txt 그대로')
        n = int(self.headers.get('Content-Length') or 0)
        os.makedirs(DIRS[kind], exist_ok=True)
        dst = os.path.join(DIRS[kind], name)
        tmp = dst + '.part'
        try:
            with open(tmp, 'wb') as f:
                left = n
                while left > 0:
                    chunk = self.rfile.read(min(1 << 20, left))
                    if not chunk:
                        break
                    f.write(chunk)
                    left -= len(chunk)
            if left:
                os.remove(tmp)
                return self._err('업로드가 중간에 끊김')
            os.replace(tmp, dst)
        except OSError as ex:
            return self._err(f'저장 실패: {ex}', 500)
        self._send(200, {'ok': True, 'kind': kind, 'name': name})

    def do_POST(self):
        p = urlparse(self.path).path
        b = self._body()
        if b is None:
            return self._err('요청 형식 오류')
        if p == '/api/settings':
            try:
                s = settings()
                s['offset'] = float(b.get('offset', 0))
                save_json(SETTINGS, s)
            except (TypeError, ValueError):
                return self._err('시계 차이는 숫자(초)')
            return self._send(200, {'ok': True})
        if p == '/api/pull':
            ok, err = start_pull(str(b.get('host', '')).strip())
            if err:
                return self._err(err)
            return self._send(200, {'ok': ok, 'msg': '시작' if ok else '이미 가져오는 중'})
        if p == '/api/create':
            name, err = create_run(b.get('video'))
            return self._send(200, {'ok': True, 'run': name}) if name else self._err(err)
        m = re.match(r'^/api/run/([^/]+)/(go_at|annotations|notes|prepare|analyze|rebuild)$', p)
        if not m:
            return self._err('없음', 404)
        name, act = unquote(m.group(1)), m.group(2)
        d = run_dir(name)
        if not d:
            return self._err('판 없음', 404)
        if act == 'go_at':
            try:
                set_go_at(name, b['go_at'])
            except (KeyError, TypeError, ValueError):
                return self._err('go_at 숫자 필요')
            return self._send(200, {'ok': True})
        if act == 'annotations':
            tags = b.get('tags')
            if not isinstance(tags, list):
                return self._err('tags 목록 필요')
            save_json(os.path.join(d, 'annotations.json'), tags)
            return self._send(200, {'ok': True})
        if act == 'notes':
            with open(os.path.join(d, 'notes.md'), 'w', encoding='utf-8') as f:
                f.write(str(b.get('text', '')))
            return self._send(200, {'ok': True})
        if act == 'rebuild':
            try:
                parse_log.build(d)
            except SystemExit as ex:
                return self._err(str(ex))
            return self._send(200, {'ok': True})
        ok, err = prepare(name) if act == 'prepare' else analyze(name)
        if err:
            return self._err(err)
        return self._send(200, {'ok': ok, 'msg': '시작' if ok else '이미 진행 중'})


def main():
    ap = argparse.ArgumentParser(description='주행 리뷰 앱')
    ap.add_argument('--port', type=int, default=8770)
    ap.add_argument('--data', help='videos/ logs/ runs/ 를 둘 폴더 (기본: 이 파일 옆)')
    a = ap.parse_args()
    global SETTINGS
    if a.data:
        base = os.path.abspath(os.path.expanduser(a.data))
        DIRS.update({k: os.path.join(base, k + 's') for k in DIRS})
        SETTINGS = os.path.join(base, 'settings.json')
    for d in DIRS.values():
        os.makedirs(d, exist_ok=True)
    print(f'주행 리뷰 앱: http://localhost:{a.port}', flush=True)
    ThreadingHTTPServer(('127.0.0.1', a.port), H).serve_forever()


if __name__ == '__main__':
    main()
