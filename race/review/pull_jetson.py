#!/usr/bin/env python3
"""Jetson 에서 주행 로그 + 배 카메라 사진을 맥으로 가져온다 (rsync, 새로 생긴 것만).

    python3 pull_jetson.py <젯슨계정>@<젯슨IP>          # 또는 ~/.ssh/config 의 별칭 (VS Code 와 같은 이름)
    python3 pull_jetson.py jetson --dest logs

가져오는 것:  ~/allinone_log_*.csv, ~/allinone_events_*.txt, ~/allinone_obs_*.jsonl(라이다 화면용)  ->  <dest>/
              ~/race_cam/<MMDD_HHMMSS>/*.jpg                  ->  <dest>/race_cam/
비밀번호 없이 접속돼야 한다 (한 번만: ssh-copy-id <젯슨계정>@<젯슨IP>).
"""
import argparse
import glob
import os
import re
import shutil
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
HOST_OK = re.compile(r'^[A-Za-z0-9_][\w.\-]*(@[\w.\-]+)?$')     # user@ip 또는 ssh 별칭 ('-' 로 시작 금지)
SSH = ['ssh', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=8']


def check_host(host):
    if not host or not HOST_OK.match(host):
        raise SystemExit(f'[오류] 젯슨 주소가 이상함: {host!r}  (예: nvidia@192.168.0.10 또는 ssh 별칭)')


def sources(host, home):
    """rsync 원본 경로. host=None 이면 home 을 로컬 폴더로 취급 (시험용)."""
    if host is None:
        logs = sorted(glob.glob(os.path.join(home, 'allinone_log_*.csv')) +
                      glob.glob(os.path.join(home, 'allinone_events_*.txt')) +
                      glob.glob(os.path.join(home, 'allinone_obs_*.jsonl')))
        cam = os.path.join(home, 'race_cam')
        return logs, (cam if os.path.isdir(cam) else None)
    return [f'{host}:{home}/allinone_log_*.csv', f'{host}:{home}/allinone_events_*.txt',
            f'{host}:{home}/allinone_obs_*.jsonl'], f'{host}:{home}/race_cam'


def rsync(srcs, dst, remote):
    cmd = ['rsync', '-a', '--partial']
    if remote:
        cmd += ['-e', ' '.join(SSH)]
    cmd += list(srcs) + [dst]
    return subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)


def count(dest):
    logs = len(glob.glob(os.path.join(dest, 'allinone_log_*.csv')))
    cams = sorted(d for d in glob.glob(os.path.join(dest, 'race_cam', '*')) if os.path.isdir(d))
    jpgs = sum(len(glob.glob(os.path.join(d, '*.jpg'))) for d in cams)
    return logs, len(cams), jpgs


def missing(msg):
    m = msg.lower()
    if 'command not found' in m:              # Jetson 에 rsync 가 없음 -> sudo apt install rsync
        return False
    return 'no such file' in m or 'no matches' in m or 'not found' in m


def pull(host, dest, home='~'):
    remote = host is not None
    if remote:
        check_host(host)
        r = subprocess.run(SSH + [host, 'true'], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        if r.returncode != 0:
            raise SystemExit(f'[오류] {host} 에 비밀번호 없이 접속이 안 됨.\n'
                             f'  맥 터미널에서 한 번만:  ssh-copy-id {host}\n'
                             f'  (Jetson 이 켜져 있고 같은 와이파이인지도 확인)\n  ssh: {r.stdout.strip()[-300:]}')
    if not shutil.which('rsync'):
        raise SystemExit('[오류] 맥에 rsync 가 없음')
    os.makedirs(dest, exist_ok=True)
    before = count(dest)
    logs, cam = sources(host, home)
    print(f'가져오는 곳: {host or home}  ->  {dest}', flush=True)

    ok = True
    # 원격 로그 두 종류는 따로 (한쪽이 없어도 다른 쪽은 받게)
    for g in ([[s] for s in logs] if remote else ([logs] if logs else [])):
        r = rsync(g, dest + '/', remote)
        if r.returncode != 0:
            if missing(r.stdout):
                print(f'  (없음) {g[0]}')
            else:
                ok = False
                print(f'  [실패] {g[0]}\n{r.stdout.strip()[-500:]}')
    if cam:
        r = rsync([cam], dest + '/', remote)
        if r.returncode != 0:
            if missing(r.stdout):
                print('  배 카메라 폴더(~/race_cam) 없음 -> 녹화 안 했으면 정상')
            else:
                ok = False
                print(f'  [실패] race_cam\n{r.stdout.strip()[-500:]}')
    else:
        print('  배 카메라 폴더 없음')

    after = count(dest)
    print(f'로그 {after[0]}판 (+{after[0] - before[0]}),  배 카메라 {after[1]}판 (+{after[1] - before[1]}), '
          f'사진 {after[2]}장 (+{after[2] - before[2]})')
    if not ok:
        raise SystemExit('[오류] 일부를 못 가져왔음 (위 메시지 확인. "rsync: command not found" 면 '
                         'Jetson 에서 sudo apt install rsync)')
    print('완료')
    return after


def main():
    ap = argparse.ArgumentParser(description='Jetson 로그·배 카메라 가져오기')
    ap.add_argument('host', help='<젯슨계정>@<젯슨IP> 또는 ~/.ssh/config 별칭')
    ap.add_argument('--dest', default=os.path.join(HERE, 'logs'))
    ap.add_argument('--home', default='~', help='Jetson 쪽 로그 폴더 (기본: 홈)')
    a = ap.parse_args()
    pull(a.host, os.path.abspath(os.path.expanduser(a.dest)), a.home)


if __name__ == '__main__':
    sys.exit(main())
