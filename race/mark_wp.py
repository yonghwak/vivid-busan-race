#!/usr/bin/env python3
"""
레이스 좌표(중간점·최종점) 기록기 - 젯슨에서 혼자 돈다 (SSH 가 끊겨도 tmux 안에서 계속 기록).

    python3 mark_wp.py            # 기록 시작 (이전 기록에 이어서)
    python3 mark_wp.py --reset    # 이전 기록 백업하고 새로
    python3 mark_wp.py --show     # 저장된 좌표만 출력하고 끝

기록 방법 (둘 다 됨):
  - 자동: 배가 움직였다가 STOP_SEC(5초) 동안 거의 안 움직이면 그동안 위치를 평균 내서 한 점 저장.
          켜는 순간 서 있던 자리는 안 찍음 (한 번 움직여야 자동 저장이 켜짐).
          직전 점과 MIN_GAP_M(3 m) 안이면 같은 자리로 보고 안 저장 (카트로 끌다 잠깐 서는 것 걸러냄).
  - 수동: 엔터 -> 최근 1초 위치 평균을 바로 저장 (거리 제한 없음).
  출발점은 안 찍음 - race_run 은 엔터 친 순간의 배 위치를 출발점으로 씀. 순서대로 중간점..., 마지막이 최종점.

저장 파일:
  ~/race_wps.txt     사람용 기록 (번호, 시각, 위도, 경도, 평균 낸 개수, 자동/수동)
  ~/race_wps_wp.txt  race_run --wp 에 그대로 넣는 한 줄  ->  python3 race_run.py --wp "$(cat ~/race_wps_wp.txt)"
틀린 점은 ~/race_wps.txt 에서 그 줄을 지우고 --show 로 다시 만들면 됨 (--show 가 _wp.txt 를 다시 씀).

GPS/INS 가 SOL_COMPUTED 일 때만 기록 (정렬 전 0,0 좌표를 찍는 일 방지).
"""
import argparse
import math
import os
import sys
import threading
import time

STOP_SEC = 5.0          # 이 시간 동안 멈춰 있으면 자동 저장
STOP_SPD = 0.15         # 이보다 느리면 '멈춤' (GPS 속도 m/s)
STOP_SPREAD_M = 0.5     # 멈춘 동안 위치가 이 반경 안에 있어야 함
MIN_GAP_M = 3.0         # 자동 저장은 직전 점과 이 거리 이상 떨어져야
LOG = os.path.expanduser('~/race_wps.txt')
WP = os.path.expanduser('~/race_wps_wp.txt')


def dist_m(a, b):
    k = math.pi / 180.0 * 6371000.0
    return math.hypot((b[0] - a[0]) * k, (b[1] - a[1]) * k * math.cos(math.radians(a[0])))


def load_points():
    pts = []
    if os.path.exists(LOG):
        for line in open(LOG, encoding='utf-8'):
            parts = line.split()
            if len(parts) >= 4 and parts[0].isdigit():
                p = (float(parts[2]), float(parts[3]))
                if pts and dist_m(pts[-1], p) < 0.05:
                    continue                             # 같은 점이 연달아 두 번 = 기록기 두 개가 동시에 저장한 것
                pts.append(p)
    return pts


LOCK = os.path.expanduser('~/.race_mark_wp.pid')


def take_lock():
    """기록기는 하나만 (두 개 돌면 같은 점이 두 번 저장됨 - 젯슨 11/27)."""
    if os.path.exists(LOCK):
        try:
            pid = int(open(LOCK).read().strip())
            os.kill(pid, 0)
            cmd = open(f'/proc/{pid}/cmdline', 'rb').read() if os.path.exists(f'/proc/{pid}/cmdline') else b'mark_wp'
            if b'mark_wp' not in cmd:
                raise ProcessLookupError                 # 재부팅 뒤 같은 번호를 다른 프로그램이 쓰는 경우 = 남은 표시일 뿐
            raise SystemExit(f'[오류] 좌표 기록기가 이미 돌고 있음 (pid {pid}). tmux 창을 확인하거나 kill {pid}')
        except (ValueError, ProcessLookupError, PermissionError, OSError):
            pass
    with open(LOCK, 'w') as f:
        f.write(str(os.getpid()))


def write_wp(pts):
    with open(WP, 'w', encoding='utf-8') as f:
        f.write(';'.join(f'{la:.8f},{lo:.8f}' for la, lo in pts) + '\n')


def show(pts):
    if not pts:
        print('저장된 좌표 없음')
        return
    for i, p in enumerate(pts):
        kind = '최종' if i == len(pts) - 1 else '중간'
        gap = f'  (앞 점에서 {dist_m(pts[i - 1], p):.1f} m)' if i else ''
        print(f'  {i + 1}. {kind}점 {p[0]:.8f}, {p[1]:.8f}{gap}')
    print(f'\n주행: python3 race_run.py --wp "$(cat {WP})" ...')


class Marker:
    """GPS 샘플을 받아 멈춤을 판정하고 점을 저장 (ROS 와 분리 - 맥에서 시험 가능)."""

    def __init__(self, pts, log=print):
        self.pts = pts
        self.log = log
        self.buf = []            # (t, lat, lon, spd) 최근 STOP_SEC + 여유
        self.stop_saved = True   # 이번 멈춤에서 이미 저장했는지 (다시 움직여야 풀림). 처음엔 True:
                                 # 세워 둔 채로 켜면 그 자리(카트 주차 자리)가 1번 점으로 찍히던 문제 (젯슨 11/27)
        self.status = '?'
        self.lock = threading.Lock()

    def feed(self, t, ok, lat, lon, spd):
        with self.lock:
            self.status = 'OK' if ok else '정렬 안 됨'
            if not ok:
                self.buf = []
                return
            self.buf.append((t, lat, lon, spd))
            while self.buf and t - self.buf[0][0] > STOP_SEC + 1.0:
                self.buf.pop(0)
            if spd > STOP_SPD * 2:
                self.stop_saved = False          # 다시 움직임 -> 다음 멈춤에서 저장 가능
            win = [b for b in self.buf if t - b[0] <= STOP_SEC]
            if self.stop_saved or len(win) < 3 or t - self.buf[0][0] < STOP_SEC:
                return
            if any(b[3] > STOP_SPD for b in win):
                return
            c = (sum(b[1] for b in win) / len(win), sum(b[2] for b in win) / len(win))
            if any(dist_m(c, (b[1], b[2])) > STOP_SPREAD_M for b in win):
                return
            self.stop_saved = True
            if self.pts and dist_m(self.pts[-1], c) < MIN_GAP_M:
                self.log(f'[멈춤] 직전 점과 {dist_m(self.pts[-1], c):.1f} m - 같은 자리로 보고 저장 안 함 (엔터로 강제 저장 가능)')
                return
            self._save(c, len(win), '자동')

    def manual(self):
        with self.lock:
            if self.status != 'OK' or not self.buf:
                self.log(f'[엔터] 저장 못 함 - GPS/INS {self.status}')
                return
            t = self.buf[-1][0]
            win = [b for b in self.buf if t - b[0] <= 1.0]
            c = (sum(b[1] for b in win) / len(win), sum(b[2] for b in win) / len(win))
            self._save(c, len(win), '수동')

    def _save(self, c, n, kind):
        self.pts.append(c)
        gap = f', 앞 점에서 {dist_m(self.pts[-2], c):.1f} m' if len(self.pts) > 1 else ''
        with open(LOG, 'a', encoding='utf-8') as f:
            f.write(f'{len(self.pts)} {time.strftime("%H:%M:%S")} {c[0]:.8f} {c[1]:.8f} n={n} {kind}\n')
        write_wp(self.pts)
        self.log(f'★ {len(self.pts)}번 점 저장 ({kind}, {n}개 평균{gap}): {c[0]:.8f}, {c[1]:.8f}')


def main():
    ap = argparse.ArgumentParser(description='레이스 좌표 기록기 (멈추면 자동 저장 / 엔터 = 바로 저장)')
    ap.add_argument('--reset', action='store_true', help='이전 기록 백업하고 새로 시작')
    ap.add_argument('--show', action='store_true', help='저장된 좌표 출력 (+ --wp 파일 다시 만들기)')
    args = ap.parse_args()
    if not args.show:
        take_lock()                                      # 기록기 이미 돌면 여기서 멈춤 - --reset 이 남의 기록을 옮겨버리기 전에 (11/27)
    if args.reset:
        for p in (LOG, WP):
            if os.path.exists(p):
                os.rename(p, p + time.strftime('.%H%M%S.bak'))   # 지우지 않고 백업
        print('이전 기록은 .bak 으로 옮김 - 새로 시작')
    pts = load_points()
    if args.show:
        if pts:
            write_wp(pts)
        show(pts)
        return

    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from smc_3000_msgs.msg import DrpvaA

    mk = Marker(pts, log=lambda m: print(m, flush=True))
    rclpy.init()
    node = rclpy.create_node('race_mark_wp')

    def cb(m):
        ok = 'SOL_COMPUTED' in m.sol_status and not (m.lat == 0.0 and m.lon == 0.0)
        mk.feed(time.time(), ok, m.lat, m.lon, math.hypot(m.ve, m.vn))
    node.create_subscription(DrpvaA, '/smc3000/drpva', cb, qos_profile_sensor_data)

    def keys():
        try:
            for _ in sys.stdin:
                mk.manual()
        except Exception:
            pass
    threading.Thread(target=keys, daemon=True).start()

    print(f'좌표 기록 시작 - 움직였다가 멈추면 {STOP_SEC:.0f}초 뒤 자동 저장 (지금 서 있는 자리는 안 찍음), '
          f'엔터 = 바로 저장. 지금까지 {len(pts)}개. Ctrl+C 끝', flush=True)
    last = 0.0
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.2)
            if time.time() - last > 5.0:
                last = time.time()
                with mk.lock:
                    b = mk.buf[-1] if mk.buf else None
                    st = mk.status
                pos = f'{b[1]:.7f}, {b[2]:.7f}, 속도 {b[3]:.2f} m/s' if b else '-'
                print(f'  [상태] GPS/INS {st} | {pos} | 저장 {len(mk.pts)}개', flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            os.remove(LOCK)
        except OSError:
            pass
    print()
    show(mk.pts)


if __name__ == '__main__':
    main()
