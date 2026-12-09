#!/usr/bin/env python3
"""RDK X5 + DCXGW10 相机连通性、帧率测试、素材录制与网页实时预览工具。"""

import argparse
import time
import cv2

from mjpeg_server import MjpegStreamServer


def open_camera(device: int, width: int, height: int, fps: int) -> cv2.VideoCapture:
    cap = cv2.VideoCapture(device, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    cap.set(cv2.CAP_PROP_FPS, fps)
    return cap


def main() -> None:
    parser = argparse.ArgumentParser(description="DCXGW10 相机检测、测试素材录制与实时预览")
    parser.add_argument("--device", type=int, default=0, help="摄像头设备号，默认 0 (/dev/video0)")
    parser.add_argument("--width", type=int, default=640, help="图像宽度，默认 640")
    parser.add_argument("--height", type=int, default=480, help="图像高度，默认 480")
    parser.add_argument("--fps", type=int, default=60, help="目标帧率，默认 60")
    parser.add_argument("--frames", type=int, default=60, help="测速采样帧数，默认 60")
    parser.add_argument("--save", type=str, default="", help="保存单帧快照路径，如 snapshot.jpg")
    parser.add_argument("--record", type=str, default="", help="录制测试视频路径，如 track_test.mp4")
    parser.add_argument("--seconds", type=float, default=8.0, help="录制时长（秒），默认 8.0；仅预览时 <=0 表示持续运行")
    parser.add_argument("--preview-port", type=int, default=0, help="开启 MJPEG 网页预览端口（如 8080），0 表示关闭")
    args = parser.parse_args()

    cap = open_camera(args.device, args.width, args.height, args.fps)
    if not cap.isOpened():
        raise RuntimeError(f"无法打开摄像头 /dev/video{args.device}")

    ok, frame = cap.read()
    if not ok or frame is None:
        cap.release()
        raise RuntimeError("摄像头已打开，但未能读取首帧图像")

    h, w = frame.shape[:2]
    print(f"[OK] /dev/video{args.device} 分辨率: {w}x{h}")

    streamer = None
    if args.preview_port > 0:
        streamer = MjpegStreamServer(port=args.preview_port)
        streamer.start()
        streamer.update(frame)
        print(f"[OK] 实时预览已开启: http://<开发板IP>:{args.preview_port}/ (Ctrl+C 退出)")

    try:
        if args.save:
            cv2.imwrite(args.save, frame)
            print(f"[OK] 已保存单帧快照: {args.save}")

        if args.record:
            fourcc = cv2.VideoWriter_fourcc(*"mp4v")
            writer = cv2.VideoWriter(args.record, fourcc, min(args.fps, 30), (w, h))
            t_end = time.time() + args.seconds
            count = 0
            print(f"[INFO] 开始录制 {args.seconds:.1f}s 原始视频到 {args.record} ...")
            while time.time() < t_end:
                ok, f = cap.read()
                if ok and f is not None:
                    writer.write(f)
                    if streamer is not None:
                        streamer.update(f)
                    count += 1
            writer.release()
            print(f"[OK] 录制完成，共写入 {count} 帧")
        elif streamer is not None:
            print("[INFO] 进入纯预览模式...")
            t_end = (time.time() + args.seconds) if args.seconds > 0 else float("inf")
            while time.time() < t_end:
                ok, f = cap.read()
                if ok and f is not None:
                    streamer.update(f)
        else:
            t0 = time.time()
            ok_count = 0
            for _ in range(args.frames):
                ok, _ = cap.read()
                if ok:
                    ok_count += 1
            dt = time.time() - t0
            real_fps = ok_count / dt if dt > 0 else 0.0
            print(f"[OK] 连续采集 {ok_count}/{args.frames} 帧，耗时 {dt:.3f}s，实测帧率: {real_fps:.1f} fps")
    except KeyboardInterrupt:
        print("\n[INFO] 已手动停止")
    finally:
        if streamer is not None:
            streamer.stop()
        cap.release()


if __name__ == "__main__":
    main()
