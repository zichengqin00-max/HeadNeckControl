"""Camera tab included in the Ubuntu HeadTool-Camera build."""
import base64
from collections import deque
import os
from pathlib import Path
import signal
import sys

from PySide6.QtCore import QProcess, QProcessEnvironment, Qt, QPointF
from PySide6.QtGui import QColor, QPainter, QPen, QPixmap, QPolygonF
from PySide6.QtWidgets import (QApplication, QComboBox, QHBoxLayout, QLabel,
                               QPushButton, QVBoxLayout, QWidget)


class CameraPage(QWidget):
    def __init__(self, window):
        super().__init__(window)
        self.window = window
        self.process = QProcess(self)
        self.process.readyReadStandardOutput.connect(self.update_output)
        self.process.readyReadStandardError.connect(self.read_error)
        self.process.finished.connect(self.finished)
        self.process.errorOccurred.connect(self.process_error)
        self.process.started.connect(self.started)
        self.error_text = ''
        self.buffer = b''
        self.stopping = False
        self.demo_running = False
        self.trace = deque(maxlen=400)
        layout = QVBoxLayout(self)
        row = QHBoxLayout()
        layout.addLayout(row)
        self.device = QComboBox()
        self.device.setEditable(True)
        self.device.addItems([str(p) for p in sorted(Path('/dev').glob('video[0-9]*'))] or ['/dev/video2'])
        row.addWidget(self.device)
        self.preview = QPushButton('开始采集')
        self.follow = QPushButton('实体跟随')
        self.demo_choice = QComboBox()
        for label, key in [('连续三轴联动', 'flow'), ('呼吸微动', 'breath'), ('左右侧倾', 'roll'), ('完整演示', 'all'), ('横八字', 'eight'), ('对角环视', 'diagonal'),
                           ('侧倾点头', 'tilt'), ('绕圈', 'circle'), ('点头', 'nod'),
                           ('摇头', 'shake'), ('转头', 'turn')]:
            self.demo_choice.addItem(label, key)
        self.demo = QPushButton('播放动作 · 2 ms')
        self.stop_button = QPushButton('停止')
        for btn in (self.preview, self.follow, self.demo_choice, self.demo, self.stop_button):
            row.addWidget(btn)
        self.stop_button.setEnabled(False)
        self.preview.clicked.connect(lambda: self.start(False))
        self.follow.clicked.connect(lambda: self.start(True))
        self.demo.clicked.connect(lambda: self.start(True, demo=True))
        self.stop_button.clicked.connect(self.stop)
        self.picture = QLabel('摄像头预览')
        self.picture.setAlignment(Qt.AlignCenter)
        layout.addWidget(self.picture, 1)
        self.status = QLabel('正对镜头后开始采集。实体跟随使用项目中已标定的八路零位。')
        self.status.setWordWrap(True)
        self.pose = QLabel('')
        self.detail = QLabel('')
        self.detail.setWordWrap(True)
        for label in (self.status, self.pose, self.detail):
            layout.addWidget(label)
        QApplication.instance().aboutToQuit.connect(self.shutdown)

    def start(self, live, demo=False):
        if self.process.state() != QProcess.NotRunning:
            return
        serial = self.window.ser
        if live and serial is not None and serial.is_open:
            self.status.setText('请先在串口页断开连接，再点实体跟随。跟随程序将接管 /dev/ttyACM0。')
            return
        root = Path(sys.executable).resolve().parent.parent
        python = Path.home()/'miniconda3/envs/headneck/bin/python'
        args = ['-u', str(root/'RaspberryPi/headtool_camera.py'), '--camera', self.device.currentText().strip()]
        if demo:
            args = ['-u', str(root/'RaspberryPi/main.py'), '--demo', self.demo_choice.currentData(), '--trace-pose']
        if not live:
            args.append('--check')
        env = QProcessEnvironment.systemEnvironment()
        for name in ('LD_LIBRARY_PATH', 'PYTHONHOME', 'PYTHONPATH', 'QT_PLUGIN_PATH'):
            env.remove(name)
        if env.contains('LD_LIBRARY_PATH_ORIG'):
            env.insert('LD_LIBRARY_PATH', env.value('LD_LIBRARY_PATH_ORIG'))
        self.process.setProcessEnvironment(env)
        self.buffer = b''
        self.error_text = ''
        self.stopping = False
        self.trace.clear()
        self.demo_running = demo
        self.pose.clear()
        self.detail.clear()
        self.preview.setEnabled(False)
        self.follow.setEnabled(False)
        self.demo.setEnabled(False)
        self.demo_choice.setEnabled(False)
        self.device.setEnabled(False)
        self.status.setText(f'500 Hz 循环演示 · {self.demo_choice.currentText()} · 点击停止结束' if demo else '正在打开摄像头…')
        self.process.start(str(python), args)

    def started(self):
        self.stop_button.setEnabled(True)
        if self.stopping:
            self.stop()

    def update_output(self):
        self.buffer += bytes(self.process.readAllStandardOutput())
        lines = self.buffer.split(b'\n')
        self.buffer = lines.pop()
        latest = None
        redraw = False
        for line in lines:
            if line.startswith(b'TRACE '):
                self.trace.append(tuple(map(float, line.split()[1:])))
                redraw = True
            elif line.startswith(b'JPEG '):
                latest = line
            elif line[:1].isdigit() or line.startswith('实发'.encode()):
                self.detail.setText(line.decode())
            elif line.startswith('姿态'.encode()):
                self.pose.setText(line.decode())
            elif line.startswith(('第 '.encode(), '八路目标'.encode())):
                self.detail.setText(line.decode())
        if redraw:
            self.draw_trace()
        if latest and not self.stopping:
            _, count, data = latest.split(b' ', 2)
            pix = QPixmap()
            if pix.loadFromData(base64.b64decode(data), 'JPG'):
                self.picture.setPixmap(pix.scaled(480,360,Qt.KeepAspectRatio,Qt.SmoothTransformation))
            self.status.setText('正在跟踪' if count == b'1' else '请保持画面中只有一张清晰的人脸')
            if count != b'1':
                self.pose.clear()

    def draw_trace(self):
        canvas = QPixmap(560, 340)
        canvas.fill(QColor('#111827'))
        painter = QPainter(canvas)
        painter.setRenderHint(QPainter.Antialiasing)
        span = max(35., max(abs(v) for row in self.trace for v in row))
        scale = 132 / span
        painter.setPen(QColor('#748195'))
        painter.drawLine(124, 170, 436, 170)
        painter.drawLine(280, 30, 280, 310)
        painter.drawText(12, 20, '水平：偏航　垂直：仰角　　IMU：Y 向前、Z 向上，相对起始位')
        painter.drawText(12, 330, f'每轴显示 ±{span:.0f}°')
        for offset, color, label in ((0, '#71b8ff', 'RBF 目标'), (2, '#ffaa59', 'IMU 实测')):
            points = QPolygonF([QPointF(280 + row[offset]*scale, 170 - row[offset+1]*scale)
                                for row in self.trace])
            painter.setPen(QPen(QColor(color), 2))
            painter.drawPolyline(points)
            painter.drawEllipse(points.last(), 3, 3)
            painter.drawText(194 + 73*offset, 330, label)
        painter.end()
        self.picture.setPixmap(canvas)

    def read_error(self):
        self.error_text = (self.error_text + bytes(self.process.readAllStandardError()).decode(errors='replace'))[-1500:]

    def stop(self):
        self.stopping = True
        pid = self.process.processId()
        if pid:
            try:
                os.kill(pid, signal.SIGINT)
            except ProcessLookupError:
                pass

    def hideEvent(self, event):
        if not self.demo_running and self.process.state() != QProcess.NotRunning:
            self.shutdown()
        super().hideEvent(event)

    def shutdown(self):
        if self.process.state() != QProcess.NotRunning:
            self.stop()
            if not self.process.waitForFinished(2500):
                self.process.kill()
                self.process.waitForFinished(1000)

    def process_error(self, error):
        if error == QProcess.FailedToStart:
            self.error_text = self.process.errorString()
            self.finished(1)

    def finished(self, code, *_):
        self.demo_running = False
        self.read_error()
        self.status.setText(self.error_text.strip() if code and self.error_text.strip() else
                            ('已结束' if not code or self.stopping else f'采集退出 ({code})'))
        self.picture.setText('摄像头预览')
        self.preview.setEnabled(True)
        self.follow.setEnabled(True)
        self.demo.setEnabled(True)
        self.demo_choice.setEnabled(True)
        self.device.setEnabled(True)
        self.stop_button.setEnabled(False)


def install_camera_page():
    original = QApplication.exec

    def run(*args):
        window = next(w for w in QApplication.topLevelWidgets() if hasattr(w, 'navigation_tabs') and hasattr(w, 'pages'))
        page = CameraPage(window)
        index = window.pages.addTab(page, '摄像头面捕')
        window.navigation_tabs.addTab('摄像头面捕')
        window.navigation_tabs.setCurrentIndex(index)
        window.pages.setCurrentIndex(index)
        return original()

    QApplication.exec = staticmethod(run)


install_camera_page()
