#!/usr/bin/env python3
"""
레이스 시뮬 실시간 보기 서버 - 브라우저에서 http://localhost:8765
    python3 sim_server.py [--port 8765]
시나리오가 끝나면 3초 뒤 다음 시나리오로 자동으로 넘어간다 (화면 버튼으로 고정/변경 가능).
"""
import argparse
import json
import math
import os
import threading
import time
from http.server import ThreadingHTTPServer, BaseHTTPRequestHandler
from urllib.parse import urlparse, parse_qs

import sim_core as sc
import race_run as rr

HERE = os.path.dirname(os.path.abspath(__file__))
LOCK = threading.Lock()
STATE = {'name': None, 'sim': None, 'speed': 2.0, 'auto': True, 'done_at': None, 'events': [],
         'history': []}                    # history = 끝난 판 결과


def start(name):
    events = []

    def log(m):
        events.append(f'{time.strftime("%H:%M:%S")} {m}')
        del events[:-40]
    s = sc.make_sim(name, log=log)
    s.go()
    STATE.update(name=name, sim=s, done_at=None, events=events)


def next_name():
    names = list(sc.SCENARIOS)
    return names[(names.index(STATE['name']) + 1) % len(names)]


def sim_loop():
    while True:
        with LOCK:
            s = STATE['sim']
            n = max(1, int(round(STATE['speed'])))
            finished = s.brain.done_t is not None or (s.t - s.brain.t_go) > 180.0
            if not finished:
                for _ in range(n):
                    s.tick()
            elif STATE['done_at'] is None:
                STATE['done_at'] = time.time()
                cfg = ('가드' if rr.CONTACT_GUARD else '') + ('+전술' if rr.TACTICS else '') + \
                      ('+보정' if rr.LIDAR_FWD else '') + ('+기억' if sc.NS['M5_MEM_SEC'] > 0 else '')
                STATE['history'].append(dict(name=STATE['name'], cfg=cfg or '엔진만', **s.result()))
                del STATE['history'][:-30]
            elif STATE['auto'] and time.time() - STATE['done_at'] > 3.0:
                start(next_name())
        time.sleep(sc.DT)


def snapshot():
    s = STATE['sim']
    b = s.brain
    hist = s.hist
    step = max(1, len(hist) // 600)
    trail = [(round(h[4], 2), round(h[5], 2)) for h in hist[::step]]
    lx, ly = s.x + sc.LIDAR_FWD * math.sin(s.psi), s.y + sc.LIDAR_FWD * math.cos(s.psi)
    pts = []
    for a, r in list(zip(*s.last_scan))[::2]:
        if r > 0.05:
            h = s.psi - a
            pts.append((round(lx + r * math.sin(h), 2), round(ly + r * math.cos(h), 2)))
    last = hist[-1] if hist else (0, 0, 0, 0, 0, 0, '')

    def ll2xy(lat, lon):
        return round((lon - sc.LON0) * sc.M_LON, 2), round((lat - sc.LAT0) * sc.M_LAT, 2)
    tracks = []
    if rr.TACTICS and b.trk.lat0 is not None:
        for tr in b.trk.tracks:
            if tr.n < 3:
                continue
            x, y = ll2xy(*b.trk.to_ll(tr.x, tr.y))
            tracks.append({'x': x, 'y': y, 'vx': round(tr.vx, 2), 'vy': round(tr.vy, 2), 'boat': b.trk.is_boat(tr),
                           'id': tr.id})
    inj = [ll2xy(*p) for p in b._inj][::2]
    mode = []
    if b.caut['since'] is not None:
        mode.append('조심 ' + ('2단계(좁은 틈)' if b.caut['level'] == 2 else '1단계'))
    if b.cross['mode']:
        mode.append('가로지르는 배: ' + ('최대 가속' if b.cross['mode'] == 'BOOST' else '양보'))
    if b._inj:
        mode.append('상대 배 추월 중')
    if b.cg['phase']:
        mode.append('걸림 복구 ' + b.cg['phase'])
    return {
        'name': STATE['name'], 'desc': sc.SCENARIOS[STATE['name']]['desc'],
        'scenarios': {k: v['desc'] for k, v in sc.SCENARIOS.items()},
        'speed': STATE['speed'], 'auto': STATE['auto'], 'guard': rr.CONTACT_GUARD,
        'lidar': bool(rr.LIDAR_FWD), 'mem': sc.NS['M5_MEM_SEC'] > 0, 'tactics': rr.TACTICS,
        'tracks': tracks, 'inj': inj, 'mode': ' · '.join(mode) or '일반 주행',
        'boat': {'x': s.x, 'y': s.y, 'psi': s.psi, 'v': s.v},
        'hull': sc.HULL, 'trail': trail, 'scan': pts,
        'obstacles': s.obs + s.low_circ, 'walls': s.walls, 'movers': [(m.x, m.y, m.r) for m in s.movers],
        'wps': [(s.x0, s.y0)] + s.wps_xy, 'leg': b.leg,
        'fwd': last[1], 'turn': last[2], 'info': last[6],
        'elapsed': (s.t - b.t_go) if b.t_go else 0.0,
        'contact': s.contact, 'contact_max': s.contact_max, 'contact_events': s.contact_events,
        'min_clear': s.min_clear, 'done': b.done_t is not None, 'result': s.result(),
        'events': STATE['events'][-12:], 'history': STATE['history'][-12:],
    }


class H(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def _send(self, code, body, ctype):
        self.send_response(code)
        self.send_header('Content-Type', ctype)
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        u = urlparse(self.path)
        q = {k: v[0] for k, v in parse_qs(u.query).items()}
        if u.path in ('/', '/index.html'):
            with open(os.path.join(HERE, 'sim_view.html'), 'rb') as f:
                return self._send(200, f.read(), 'text/html; charset=utf-8')
        if u.path == '/state':
            with LOCK:
                body = json.dumps(snapshot(), ensure_ascii=False).encode()
            return self._send(200, body, 'application/json; charset=utf-8')
        if u.path == '/ctl':
            with LOCK:
                if 'speed' in q:
                    STATE['speed'] = max(1.0, min(10.0, float(q['speed'])))
                if 'auto' in q:
                    STATE['auto'] = q['auto'] == '1'
                if 'guard' in q:
                    rr.CONTACT_GUARD = q['guard'] == '1'
                if 'lidar' in q:
                    rr.LIDAR_FWD = sc.LIDAR_FWD if q['lidar'] == '1' else 0.0
                if 'mem' in q:
                    sc.NS['M5_MEM_SEC'] = 2.0 if q['mem'] == '1' else 0.0
                if 'tactics' in q:
                    rr.TACTICS = q['tactics'] == '1'
                if 'scenario' in q and q['scenario'] in sc.SCENARIOS:
                    start(q['scenario'])
                elif any(k in q for k in ('restart', 'guard', 'lidar', 'mem', 'tactics')):
                    start(STATE['name'])
            return self._send(200, b'{"ok":true}', 'application/json')
        self._send(404, b'not found', 'text/plain')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--port', type=int, default=8765)
    args = ap.parse_args()
    start(list(sc.SCENARIOS)[0])
    threading.Thread(target=sim_loop, daemon=True).start()
    print(f'시뮬 보기: http://localhost:{args.port}', flush=True)
    ThreadingHTTPServer(('127.0.0.1', args.port), H).serve_forever()


if __name__ == '__main__':
    main()
