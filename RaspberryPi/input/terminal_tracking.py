"""Head rotation sources for the serial terminal."""
from pathlib import Path
import socket

import numpy as np

from config import Config
from main_serial import decode_arkit_pose


def arkit_poses():
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.bind((Config.ip, Config.port))
        sock.settimeout(0.1)
        print(f'等待 ARKit UDP {Config.port}', flush=True)
        while True:
            try:
                packet, _ = sock.recvfrom(65535)
                pose = decode_arkit_pose(packet)
            except (socket.timeout, ValueError):
                pose = None
            yield pose


def camera_poses(device=None, preview=None):
    import cv2

    model = Path(__file__).with_name('models') / 'face_detection_yunet_2023mar.onnx'
    detector = cv2.FaceDetectorYN.create(str(model), '', (640, 480))
    # Right eye, left eye, nose, right and left mouth corners in image coordinates.
    landmarks = np.array([[-32,-28,24], [32,-28,24], [0,0,0],
                          [-25,30,17], [25,30,17]], dtype=np.float64)
    devices = [device] if device is not None else sorted(Path('/dev').glob('video[0-9]*'))
    for path in devices:
        camera = cv2.VideoCapture(str(path), cv2.CAP_V4L2)
        if camera.isOpened():
            break
        camera.release()
    else:
        raise OSError('找不到可采集的摄像头')
    try:
        camera.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        camera.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        camera.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        print(f'摄像头 {path} 已打开。请正对镜头，首次识别的姿态用作中立位。', flush=True)
        neutral = None
        previous = None
        while True:
            ok, frame = camera.read()
            if not ok:
                raise OSError('摄像头采集失败')
            h, w = frame.shape[:2]
            detector.setInputSize((w,h))
            _, faces = detector.detect(frame)
            if preview is not None:
                preview(frame, faces)
            if faces is None or len(faces) != 1:
                previous = None
                yield None
                continue
            points = faces[0,4:14].astype(np.float64).reshape(5,2)
            intrinsics = np.array([[w,0,w/2],[0,w,h/2],[0,0,1.]], dtype=np.float64)
            if previous is None:
                # Start on the frontal solution, with depth estimated from eye separation.
                separation = np.linalg.norm(points[1] - points[0])
                if separation < 1:
                    yield None
                    continue
                depth = w * 64. / separation
                nose = points[2]
                rot = np.zeros((3,1))
                trans = np.array([[(nose[0]-w/2)*depth/w], [(nose[1]-h/2)*depth/w], [depth]])
            else:
                rot, trans = previous
            ok, rot, trans = cv2.solvePnP(landmarks, points, intrinsics, None, rot, trans,
                                           useExtrinsicGuess=True, flags=cv2.SOLVEPNP_ITERATIVE)
            if not ok or trans[2,0] <= 0 or not np.isfinite(rot).all():
                previous = None
                yield None
                continue
            previous = rot, trans
            orientation, _ = cv2.Rodrigues(rot)
            if neutral is None:
                neutral = orientation.copy()
            pitch, yaw, roll = cv2.RQDecomp3x3(orientation @ neutral.T)[0]
            yield pitch, -yaw, -roll
    finally:
        camera.release()
