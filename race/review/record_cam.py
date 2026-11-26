#!/usr/bin/env python3
"""
배 카메라(ZED) 화면 저장 - Jetson 에서 race_run.py 와 '별도 프로세스'로 켠다 (주행 코드는 안 건드림)

저장: ~/race_cam/<MMDD_HHMMSS>/HHMMSS_mmm.jpg   (파일명 = Jetson 시계 -> 로그 CSV 와 자동으로 시간이 맞음)
      화면 왼쪽 위에 시각 + 그 순간 /cmd_final 명령(전진/회전) 이 찍힘
      JPG 낱장이라 전원이 끊겨도 그 직전까지 다 남는다 (동영상 파일은 끝에 닫혀야 열림)

실행 (장비 노드 켠 뒤, 주행 노드와 다른 터미널):
    nice -n 10 python3 ~/record_cam.py                         # 기본: ZED 원본 5 fps, 가로 640
    nice -n 10 python3 ~/record_cam.py --topic camera/debug_image   # 색 탐지 박스가 그려진 화면
    nice -n 10 python3 ~/record_cam.py --fps 3 --width 480     # Jetson 이 버거우면 낮춤
끄기: Ctrl+C

용량: 640px 5 fps 기준 약 40 KB x 300장/분 = 12 MB/분 (5분 판 = 60 MB). 디스크 여유 1 GB 아래면 자동 정지.
주의: 처음 연습 때 이걸 켠 상태에서 `ros2 topic hz /scan` 과 주행 로그 10 Hz 가 유지되는지 꼭 확인할 것.
"""
import argparse
import datetime
import os
import shutil
import sys
import time

import numpy as np

MIN_FREE_GB = 1.0


def image_to_bgr(encoding, height, width, step, data):
    """sensor_msgs/Image -> BGR numpy (cv_bridge 없이). 모르는 인코딩이면 None"""
    enc = encoding.lower()
    ch = {'bgra8': 4, 'rgba8': 4, 'bgr8': 3, 'rgb8': 3, 'mono8': 1, '8uc1': 1, '8uc3': 3, '8uc4': 4}.get(enc)
    if ch is None:
        return None
    buf = np.frombuffer(bytes(data) if not isinstance(data, (bytes, bytearray)) else data, dtype=np.uint8)
    img = buf.reshape(height, step)[:, :width * ch].reshape(height, width, ch)
    if enc in ('bgra8', '8uc4'):
        return np.ascontiguousarray(img[:, :, :3])
    if enc == 'rgba8':
        return np.ascontiguousarray(img[:, :, 2::-1])
    if enc == 'rgb8':
        return np.ascontiguousarray(img[:, :, ::-1])
    if ch == 1:
        return np.ascontiguousarray(np.repeat(img, 3, axis=2))
    return np.ascontiguousarray(img)


def stamp_name(now):
    return now.strftime('%H%M%S_') + f'{now.microsecond // 1000:03d}.jpg'


def main():
    ap = argparse.ArgumentParser(description='배 카메라 저장 (레이스 사후분석용)')
    ap.add_argument('--topic', default='/zed/zed_node/rgb/color/rect/image')
    ap.add_argument('--compressed', action='store_true', help='sensor_msgs/CompressedImage 토픽일 때')
    ap.add_argument('--fps', type=float, default=5.0)
    ap.add_argument('--width', type=int, default=640)
    ap.add_argument('--quality', type=int, default=80)
    ap.add_argument('--out', default='~/race_cam')
    args, rest = ap.parse_known_args()

    import cv2
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from geometry_msgs.msg import Twist
    from sensor_msgs.msg import CompressedImage, Image

    out_dir = os.path.join(os.path.expanduser(args.out), datetime.datetime.now().strftime('%m%d_%H%M%S'))
    os.makedirs(out_dir, exist_ok=True)

    class Rec(Node):
        def __init__(self):
            super().__init__('race_cam_recorder')
            self.period = 1.0 / max(args.fps, 0.1)
            self.t_last = 0.0
            self.n = 0
            self.bad = 0
            self.cmd = None
            self.t_cmd = 0.0
            self.t_report = time.time()
            self.t_disk = 0.0
            self.stopped = False
            typ = CompressedImage if args.compressed else Image
            self.create_subscription(typ, args.topic, self.cb, qos_profile_sensor_data)
            self.create_subscription(Twist, '/cmd_final', self.cmd_cb, 10)
            self.get_logger().info(f'[카메라 저장] {args.topic} -> {out_dir} ({args.fps:.0f} fps, 가로 {args.width})')

        def cmd_cb(self, m):
            self.cmd = (m.linear.x, m.angular.z)
            self.t_cmd = time.time()

        def cb(self, m):
            if self.stopped:
                return
            now_t = time.time()
            if now_t - self.t_last < self.period:
                return
            self.t_last = now_t
            if now_t - self.t_disk > 10:
                self.t_disk = now_t
                free = shutil.disk_usage(out_dir).free / 1e9
                if free < MIN_FREE_GB:
                    self.stopped = True
                    self.get_logger().error(f'[카메라 저장] 디스크 여유 {free:.1f} GB -> 저장 중지 (주행에는 영향 없음)')
                    return
            try:
                if args.compressed:
                    img = cv2.imdecode(np.frombuffer(bytes(m.data), np.uint8), cv2.IMREAD_COLOR)
                else:
                    img = image_to_bgr(m.encoding, m.height, m.width, m.step, m.data)
                if img is None:
                    self.bad += 1
                    if self.bad == 1:
                        self.get_logger().warn(f'[카메라 저장] 모르는 인코딩 {getattr(m, "encoding", "?")} -> 건너뜀')
                    return
                h, w = img.shape[:2]
                if w > args.width:
                    img = cv2.resize(img, (args.width, int(h * args.width / w)), interpolation=cv2.INTER_AREA)
                now = datetime.datetime.now()
                txt = now.strftime('%H:%M:%S.') + f'{now.microsecond // 100000}'
                if self.cmd is not None and now_t - self.t_cmd < 1.0:
                    txt += f'  cmd {self.cmd[0]:+.2f} {self.cmd[1]:+.2f}'
                else:
                    txt += '  cmd -'
                cv2.putText(img, txt, (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 4, cv2.LINE_AA)
                cv2.putText(img, txt, (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 1, cv2.LINE_AA)
                cv2.imwrite(os.path.join(out_dir, stamp_name(now)), img, [cv2.IMWRITE_JPEG_QUALITY, args.quality])
                self.n += 1
            except Exception as ex:          # 저장 실패가 노드를 죽이지 않게
                self.bad += 1
                if self.bad % 50 == 1:
                    self.get_logger().warn(f'[카메라 저장] 실패 {self.bad}회: {ex}')
            if now_t - self.t_report > 10:
                self.t_report = now_t
                self.get_logger().info(f'[카메라 저장] {self.n}장 (실패 {self.bad})')

    rclpy.init(args=[sys.argv[0]] + rest)
    node = Rec()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        print(f'[카메라 저장] 끝: {node.n}장 -> {out_dir}')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
