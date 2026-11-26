#!/usr/bin/env python3
"""리뷰 앱 서버 API 검증 (임시 폴더에서 실제 HTTP 로 돌림).
    cd race/review && python3 -m unittest test_review_app      (ffmpeg 필요)
"""
import http.client
import json
import os
import shutil
import sys
import tempfile
import threading
import unittest
from http.server import ThreadingHTTPServer
from urllib.parse import quote

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import review_app as ra  # noqa: E402
from test_review import ff, make_run  # noqa: E402


@unittest.skipUnless(shutil.which('ffmpeg'), 'ffmpeg 없음')
class AppApi(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.d = tempfile.mkdtemp()
        cls.old = (dict(ra.DIRS), ra.SETTINGS)
        for k in ra.DIRS:
            ra.DIRS[k] = os.path.join(cls.d, k + 's')
            os.makedirs(ra.DIRS[k])
        ra.SETTINGS = os.path.join(cls.d, 'settings.json')
        src = os.path.join(cls.d, 'src')
        os.makedirs(src)
        make_run(src)                                      # 출발 14:05:00
        cls.csv = os.path.join(src, 'allinone_log_1127_140400.csv')
        cls.ev = os.path.join(src, 'allinone_events_1127_140400.txt')
        cls.video = os.path.join(src, 'shore 1.mov')       # 공백 있는 이름도
        ff('-f', 'lavfi', '-i', 'testsrc=size=160x120:rate=5:duration=120', '-pix_fmt', 'yuv420p',
           '-metadata', 'com.apple.quicktime.creationdate=2026-11-27T14:04:50+0900',
           '-movflags', 'use_metadata_tags', cls.video)
        cls.srv = ThreadingHTTPServer(('127.0.0.1', 0), ra.H)
        cls.port = cls.srv.server_address[1]
        threading.Thread(target=cls.srv.serve_forever, daemon=True).start()

    @classmethod
    def tearDownClass(cls):
        cls.srv.shutdown()
        ra.DIRS.update(cls.old[0])
        ra.SETTINGS = cls.old[1]
        shutil.rmtree(cls.d, ignore_errors=True)

    def req(self, method, path, body=None, headers=None, raw=False):
        c = http.client.HTTPConnection('127.0.0.1', self.port, timeout=30)
        if isinstance(body, (dict, list)):
            body = json.dumps(body).encode()
            headers = dict(headers or {}, **{'Content-Type': 'application/json'})
        c.request(method, path, body=body, headers=headers or {})
        r = c.getresponse()
        data = r.read()
        c.close()
        return r.status, (data if raw else json.loads(data or b'{}')), dict(r.getheaders())

    def upload(self, path):
        with open(path, 'rb') as f:
            return self.req('PUT', '/api/upload?name=' + quote(os.path.basename(path)), f.read())

    def test_1_flow(self):
        # 업로드 -> 자동 매칭 -> 판 만들기 -> 판 정보 -> 출발 확정 -> 태그 -> 메모
        for p in (self.csv, self.ev, self.video):
            s, j, _ = self.upload(p)
            self.assertEqual(s, 200, j)
        s, inbox, _ = self.req('GET', '/api/inbox')
        self.assertEqual(len(inbox['logs']), 1)
        v = inbox['videos'][0]
        self.assertTrue(v['ok'], v)
        self.assertAlmostEqual(v['go_at'], 10.0, delta=0.2)
        s, j, _ = self.req('POST', '/api/create', {'video': v['name']})
        self.assertEqual(s, 200, j)
        run = j['run']
        s, info, _ = self.req('GET', '/api/run/' + run)
        self.assertEqual(info['video'], 'shore.mov')
        self.assertAlmostEqual(info['timeline']['finish_t'], 100.2)
        self.assertFalse(info['go_at_confirmed'])
        st = info['timeline']['states']
        self.assertLess(st[60]['t'] - st[59]['t'], 0.35)                    # 0.2초 간격 상태
        s, j, _ = self.req('POST', f'/api/run/{run}/go_at', {'go_at': 10.3})
        self.assertEqual(s, 200)
        self.req('POST', f'/api/run/{run}/annotations', {'tags': [{'t': 41.0, 'code': 'B1', 'text': '부표'}]})
        self.req('POST', f'/api/run/{run}/notes', {'text': '바람 강함'})
        s, info, _ = self.req('GET', '/api/run/' + run)
        self.assertTrue(info['go_at_confirmed'])
        self.assertEqual(info['go_at'], 10.3)
        self.assertEqual(info['annotations'][0]['code'], 'B1')
        self.assertEqual(info['notes'], '바람 강함')
        s, inbox, _ = self.req('GET', '/api/inbox')
        self.assertEqual(inbox['videos'][0]['run'], run)                      # 이미 만든 판은 '열기'
        s, runs, _ = self.req('GET', '/api/runs')
        self.assertEqual(runs[0]['n_tags'], 1)
        # 영상 Range (탐색)
        s, data, h = self.req('GET', f'/media/{run}/shore.mov', headers={'Range': 'bytes=100-199'}, raw=True)
        self.assertEqual(s, 206)
        self.assertEqual(len(data), 100)
        self.assertTrue(h['Content-Range'].startswith('bytes 100-199/'))
        s, j, _ = self.req('GET', f'/api/run/{run}/prompt')
        self.assertIn('report.md', j['prompt'])

    def test_bad_uploads(self):
        s, _, _ = self.req('PUT', '/api/upload?name=evil.sh', b'x')
        self.assertEqual(s, 400)
        s, _, _ = self.req('PUT', '/api/upload?name=random.csv', b'x')
        self.assertEqual(s, 400)                                                # 로그 이름 규칙
        s, _, _ = self.req('PUT', '/api/upload?name=..%2F..%2Fx.mp4', b'x')
        self.assertEqual(s, 200)                                                # basename 만 남아 videos/x.mp4
        self.assertTrue(os.path.exists(os.path.join(ra.DIRS['video'], 'x.mp4')))
        os.remove(os.path.join(ra.DIRS['video'], 'x.mp4'))

    def test_path_traversal(self):
        os.makedirs(os.path.join(ra.DIRS['run'], 'r1'), exist_ok=True)
        s, _, _ = self.req('GET', '/media/r1/..%2F..%2Fsettings.json', raw=True)
        self.assertIn(s, (403, 404))
        s, _, _ = self.req('GET', '/media/..%2Fx/a', raw=True)
        self.assertIn(s, (403, 404))

    def test_index(self):
        s, data, _ = self.req('GET', '/', raw=True)
        self.assertEqual(s, 200)
        self.assertIn('주행 리뷰', data.decode())


if __name__ == '__main__':
    unittest.main()
