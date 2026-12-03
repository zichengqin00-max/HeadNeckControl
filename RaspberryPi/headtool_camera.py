"""Stream camera previews to the HeadTool tab through its private stdout pipe."""
import base64
import sys
import time

import cv2

from main import main


class CameraPreview:
    def __init__(self):
        self.last_frame = 0.

    def __call__(self, frame, faces):
        now = time.monotonic()
        if now - self.last_frame < .1:
            return
        self.last_frame = now
        image = frame.copy()
        if faces is not None:
            for face in faces:
                x, y, w, h = map(int, face[:4])
                cv2.rectangle(image, (x,y), (x+w,y+h), (50,220,100), 2)
                for point in face[4:14].reshape(5, 2):
                    cv2.circle(image, tuple(map(int, point)), 3, (0,220,255), -1)
        ok, jpeg = cv2.imencode('.jpg', image, [cv2.IMWRITE_JPEG_QUALITY, 70])
        if ok:
            count = 0 if faces is None else len(faces)
            print('JPEG', count, base64.b64encode(jpeg).decode('ascii'), flush=True)


if __name__ == '__main__':
    try:
        sys.exit(main(camera_preview=CameraPreview()))
    except KeyboardInterrupt:
        pass
    except Exception as exc:
        sys.exit(str(exc))
