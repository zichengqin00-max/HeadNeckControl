"""HeadNeckControl Qt desktop application. Default: offline preview."""
import argparse
import math
from pathlib import Path
import socket
import sys
import time
from PySide6.QtCore import Qt, QTimer
from PySide6.QtWidgets import (QApplication, QMainWindow, QWidget, QVBoxLayout,
    QHBoxLayout, QGridLayout, QFormLayout, QTabWidget, QLabel, QPushButton,
    QLineEdit, QDoubleSpinBox, QSpinBox, QSlider, QTableWidget, QTableWidgetItem,
    QFileDialog, QMessageBox, QComboBox, QCheckBox, QPlainTextEdit, QHeaderView)
from config import Config
from controller.head_mapper import HeadMapper
from controller.servo_adapter import Mapping
from controller.serial_servo_controller import load_mapping
from controller.gui_preview import PreviewMotion
from controller.gui_worker import BoardWorker
from main_serial import animation_frames, decode_arkit_pose
from controller.motion_sources import wave_pose

ROOT = Path(__file__).resolve().parent


class Window(QMainWindow):
    def __init__(self, matrix, mapping=None):
        super().__init__()
        Config.DEBUG, Config.is_anim = True, True
        self.mapper = HeadMapper(str(matrix))
        neutral = self.mapper.map([0.,0.,0.])
        self.preview = PreviewMotion(self.mapper, load_mapping(mapping) if mapping else
            tuple(Mapping(i+1,v,1,.1) for i,v in enumerate(neutral)))
        self.worker = None
        self.source = None
        self.source_live = False
        self.sock = None
        self.setWindowTitle('HeadNeckControl · Ubuntu')
        self.resize(1100, 760)
        body = QWidget(); self.setCentralWidget(body)
        layout = QVBoxLayout(body)
        self.banner = QLabel('离线预览 · 不连接舵机 · 假设映射不可用于实体' if not mapping else '离线预览 · 使用指定映射，未验证实体')
        layout.addWidget(self.banner)
        self.tabs = QTabWidget(); layout.addWidget(self.tabs)
        self.device_tab(); self.pose_tab(); self.servo_tab(); self.action_tab(); self.feedback_tab()
        self.timer = QTimer(self); self.timer.setInterval(20); self.timer.timeout.connect(self.tick); self.timer.start()

    def page(self, title):
        w = QWidget(); lay = QVBoxLayout(w); self.tabs.addTab(w,title); return lay

    def button(self, title, callback, layout):
        b=QPushButton(title); b.clicked.connect(callback); layout.addWidget(b); return b

    def device_tab(self):
        lay=self.page('设备连接'); form=QFormLayout(); lay.addLayout(form)
        self.device=QLineEdit('/dev/ttyACM0'); form.addRow('USB 串口 · 115200',self.device)
        self.mapping=QLineEdit(); self.profile=QLineEdit()
        for name,field in [('实体映射 JSON',self.mapping),('实体安全配置 JSON',self.profile)]:
            row=QHBoxLayout(); row.addWidget(field); self.button('选择',lambda checked=False,f=field:self.pick(f),row); form.addRow(name,row)
        self.monitor_btn=self.button('只读连接（不发送指令）',lambda:self.connect_board(False),lay)
        self.init_btn=self.button('初始化实体会话（只读参数查询）',lambda:self.connect_board(True),lay)
        self.arm_btn=self.button('确认并使能实体',self.arm,lay)
        self.stop_btn=self.button('停止主机发送并断开（非急停）',self.disconnect,lay)
        self.exit_btn=self.button('正常退出模式并断开',lambda:self.disconnect(exit_mode=True),lay)
        lay.addWidget(QLabel('实体仅允许经确认的 XYZ 目标及授权动作；独立舵机仍为预览。\n停止主机发送不保证舵机解除力矩，必须具备独立物理急停。'))
        lay.addStretch()

    def pick(self, field):
        path,_=QFileDialog.getOpenFileName(self,'选择配置','','JSON (*.json)')
        if path: field.setText(path)

    def pose_tab(self):
        lay=self.page('自由姿态 XYZ'); self.axes=[]; self.axis_labels=[]
        for i,name in enumerate('XYZ'):
            row=QHBoxLayout(); row.addWidget(QLabel(name)); s=QSlider(Qt.Orientation.Horizontal)
            lo,hi=self.mapper.neck_angle_minmax[2*i:2*i+2]; s.setRange(math.ceil(lo*10),math.floor(hi*10)); s.setValue(0)
            value=QLabel('0.0°'); s.valueChanged.connect(lambda v,l=value:l.setText(f'{v/10:.1f}°'))
            s.valueChanged.connect(self.pose_changed); row.addWidget(s); row.addWidget(value); lay.addLayout(row); self.axes.append(s); self.axis_labels.append(value)
        self.continuous=QCheckBox('实体滑块连续更新目标（关闭后最后目标仍可能执行）'); lay.addWidget(self.continuous)
        self.continuous.toggled.connect(self.continuous_changed)
        self.send_btn=self.button('提交当前 XYZ 目标',self.submit_pose,lay)
        self.button('滑块归零（实体模式不自动发送，除非连续发送已开启）',self.zero,lay)
        self.button('停止动作（实体断开）',self.stop_action,lay)
        lay.addWidget(QLabel('XYZ 沿用上游坐标定义，实际俯仰/偏航/侧倾对应关系需确认。')); lay.addStretch()

    def servo_tab(self):
        lay=self.page('八路 Pos / Kp / Kd'); grid=QGridLayout(); lay.addLayout(grid)
        self.positions=[]; self.kps=[]; self.kds=[]
        for j,s in enumerate(('通道','目标位置 °','Kp uint8','Kd uint8')): grid.addWidget(QLabel(s),0,j)
        for i,a in enumerate(self.preview.limits):
            p=QDoubleSpinBox(); p.setDecimals(2); p.setRange(a.minimum,a.maximum); p.setValue(a.zero)
            kp=QSpinBox(); kd=QSpinBox()
            for g in (kp,kd): g.setRange(0,254); g.setValue(32)
            self.positions.append(p); self.kps.append(kp); self.kds.append(kd)
            for j,w in enumerate((QLabel(f'S{i+1}'),p,kp,kd)): grid.addWidget(w,i+1,j)
        self.direct_btn=self.button('应用八路参数（仅离线预览）',self.direct,lay)
        self.button('停止预览运动（实体断开）',self.stop_action,lay); lay.addStretch()

    def action_tab(self):
        lay=self.page('动作 / ARKit'); self.action=QComboBox(); self.action.addItems(['X 单轴','Y 单轴','Z 单轴','XYZ 复合']); lay.addWidget(self.action)
        self.amp=QDoubleSpinBox(); self.amp.setRange(.1,10); self.amp.setValue(3); self.amp.setSuffix('° 振幅'); lay.addWidget(self.amp)
        self.period=QDoubleSpinBox(); self.period.setRange(2,20); self.period.setValue(5); self.period.setSuffix(' s 周期'); lay.addWidget(self.period)
        self.wave_btn=self.button('运行一周期动作（XYZ）',self.wave,lay)
        self.anim_btn=self.button('运行原始 .anim 文件（单次）',self.anim,lay)
        self.bind=QLineEdit('127.0.0.1'); lay.addWidget(self.bind)
        self.peer=QLineEdit(); self.peer.setPlaceholderText('实体 ARKit 必填：可信发送设备 IPv4'); lay.addWidget(self.peer)
        self.arkit_btn=self.button('监听 ARKit UDP 9003',self.arkit,lay)
        lay.addWidget(QLabel('每次实体动作均需确认；结束或数据超时将停止主机发送并断开，非物理急停。'))
        self.button('停止动作 / UDP（实体断开）',self.stop_action,lay); lay.addStretch()

    def feedback_tab(self):
        lay=self.page('实时反馈 / 通信'); self.table=QTableWidget(8,8); self.table.setHorizontalHeaderLabels(['通道','预览Pos°','实体目标°','实际Pos°','速度°/s','负载','温度','错误码']); self.table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
        self.table.setEditTriggers(QTableWidget.EditTrigger.NoEditTriggers); lay.addWidget(self.table)
        self.info=QLabel('未连接实体'); lay.addWidget(self.info)
        self.hex=QPlainTextEdit(); self.hex.setReadOnly(True); self.hex.setMaximumHeight(100); lay.addWidget(QLabel('离线 TX 预览（41 B，非已发送帧）')); lay.addWidget(self.hex)

    def gains(self): return [v.value() for v in self.kps],[v.value() for v in self.kds]
    def pose(self): return tuple(s.value()/10 for s in self.axes)
    def error(self, exc): self.statusBar().showMessage(str(exc),8000)
    def active_worker(self): return self.worker is not None and self.worker.thread.is_alive()
    def require_preview(self):
        if self.active_worker(): raise RuntimeError('请先断开实体会话，再启动离线动作')
    def stop_preview(self):
        self.source=None
        self.source_live=False
        if self.sock: self.sock.close(); self.sock=None
        self.preview.stop()
    def stop_action(self):
        self.stop_preview()
        if self.active_worker(): self.disconnect()
    def authorize_action(self):
        if not self.active_worker(): return False
        if self.worker.snapshot()[0]!='armed': raise RuntimeError('实体未使能')
        if self.source: raise RuntimeError('已有动作，先停止并重新使能')
        if QMessageBox.question(self,'实体动作确认','确认当前动作的组合轨迹、负载和物理急停均已核实？动作结束时将停止主机发送并断开（非急停）。',QMessageBox.StandardButton.Yes|QMessageBox.StandardButton.No,QMessageBox.StandardButton.No)!=QMessageBox.StandardButton.Yes:
            raise RuntimeError('取消实体动作')
        self.continuous.setChecked(False)
        return True
    def pose_changed(self):
        if len(self.axes)!=3: return
        try:
            if self.active_worker():
                if not self.source and self.continuous.isChecked() and self.worker.snapshot()[0]=='armed': self.worker.set_pose(self.pose())
            else:
                self.stop_preview(); self.preview.set_pose(self.pose(),*self.gains())
        except Exception as exc: self.error(exc)
    def continuous_changed(self, enabled):
        if enabled and (self.source or not self.active_worker() or self.worker.snapshot()[0]!='armed'):
            self.continuous.setChecked(False)
    def submit_pose(self):
        try:
            if self.active_worker():
                if self.source: raise RuntimeError('自动动作期间禁止手动姿态覆盖')
                self.worker.set_pose(self.pose())
            else: self.stop_preview(); self.preview.set_pose(self.pose(),*self.gains())
        except Exception as exc: self.error(exc)
    def zero(self):
        # Set all axes atomically; no intermediate multi-axis target.
        for s,label in zip(self.axes,self.axis_labels):
            s.blockSignals(True); s.setValue(0); s.blockSignals(False); label.setText('0.0°')
        if not self.active_worker() or self.continuous.isChecked(): self.submit_pose()
    def direct(self):
        try: self.require_preview(); self.stop_preview(); self.preview.set_positions([p.value() for p in self.positions],*self.gains())
        except Exception as exc: self.error(exc)
    def wave(self):
        try:
            live=self.authorize_action(); self.stop_preview(); self.source=('wave',time.monotonic(),self.action.currentIndex(),self.amp.value(),self.period.value()); self.source_live=live
        except Exception as exc: self.error(exc)
    def anim(self):
        try:
            path,_=QFileDialog.getOpenFileName(self,'动画',str(ROOT/'anim_data'),'Animation (*.anim)')
            if path:
                live=self.authorize_action(); self.stop_preview(); self.source=('anim',time.monotonic(),iter(animation_frames(path)),0); self.source_live=live
        except Exception as exc: self.error(exc)
    def arkit(self):
        try:
            live=self.authorize_action(); peer=self.peer.text().strip()
            if live:
                socket.inet_pton(socket.AF_INET,peer)
                if peer=='0.0.0.0': raise ValueError('需要明确的发送端地址')
            self.stop_preview(); self.sock=socket.socket(socket.AF_INET,socket.SOCK_DGRAM); self.sock.setblocking(False); self.sock.bind((self.bind.text().strip(),9003)); self.source=('arkit',time.monotonic(),peer if live else None); self.source_live=live
        except Exception as exc:
            self.stop_action(); self.error(exc)
    def connect_board(self, live):
        try:
            if self.active_worker(): raise RuntimeError('已有串口会话')
            self.stop_preview(); self.continuous.setChecked(False)
            mapping,profile=self.mapping.text().strip(),self.profile.text().strip()
            if live and not (mapping and profile): raise ValueError('必须选择已确认的实体映射和安全配置')
            self.worker=BoardWorker(self.device.text().strip(),mapping=mapping if live else None,profile=profile if live else None,mapper=self.mapper)
            self.worker.start()
        except Exception as exc: self.error(exc)
    def arm(self):
        if not self.active_worker(): return
        result=QMessageBox.question(self,'实体运动使能','确认机械结构已支撑、映射/增益/工作区已核实、物理急停可用？使能会请求调试模式，不自动提交目标。',QMessageBox.StandardButton.Yes|QMessageBox.StandardButton.No,QMessageBox.StandardButton.No)
        if result==QMessageBox.StandardButton.Yes:
            try: self.worker.request_arm()
            except Exception as exc: self.error(exc)
    def disconnect(self, checked=False, *, exit_mode=False):
        self.continuous.setChecked(False)
        self.stop_preview()
        if self.active_worker(): self.worker.stop(exit_mode=exit_mode)
    def advance_source(self):
        if not self.source: return
        kind,*args=self.source; now=time.monotonic(); pose=None
        if kind=='wave':
            start,axis,amp,period=args
            if now-start>=period: raise StopIteration
            pose=wave_pose(now-start,axis,amp,period)
        elif kind=='anim':
            start,frames,index=args
            # Bound catch-up; stop instead of accumulating a backlog.
            due=int((now-start)*30)+1-index
            if due>(3 if self.source_live else 120): raise RuntimeError('动画延迟过大')
            for _ in range(max(0,due)): pose=next(frames); index+=1
            self.source=('anim',start,frames,index)
        elif kind=='arkit':
            last,peer=args
            for _ in range(128):
                try: packet,addr=self.sock.recvfrom(2048)
                except BlockingIOError: break
                if peer is not None and addr[0]!=peer: continue
                try: pose=decode_arkit_pose(packet); last=now
                except ValueError: continue
            self.source=('arkit',last,peer)
            if now-last>.5:
                if self.source_live: raise RuntimeError('ARKit 信号超时')
                self.preview.stop()
        if pose is not None:
            if self.source_live:
                if not self.active_worker() or self.worker.snapshot()[0]!='armed': raise RuntimeError('实体会话已失效')
                self.worker.set_pose(pose)
            else: self.preview.set_pose(pose,*self.gains())
    def tick(self):
        try:
            if self.source_live and (not self.active_worker() or self.worker.snapshot()[0]!='armed'):
                raise RuntimeError('实体会话已停止')
            if self.source: self.advance_source()
            current,frame=self.preview.tick()
        except StopIteration:
            if self.source_live: self.stop_action()
            else: self.stop_preview()
            return
        except Exception as exc:
            if self.source_live: self.stop_action()
            else: self.stop_preview()
            self.error(exc); return
        state,status,live_current,err=('idle',None,None,None)
        if self.worker:
            self.worker.pulse(); state,status,live_current,err=self.worker.snapshot()
        active=self.active_worker(); armed=state=='armed' and active
        self.monitor_btn.setEnabled(not active); self.init_btn.setEnabled(not active); self.arm_btn.setEnabled(state=='initialized' and active)
        self.stop_btn.setEnabled(active); self.exit_btn.setEnabled(active and state=='armed'); self.continuous.setEnabled(armed)
        if not armed: self.continuous.setChecked(False)
        self.direct_btn.setEnabled(not active)
        for b in (self.wave_btn,self.anim_btn,self.arkit_btn): b.setEnabled(not self.source and (not active or armed))
        self.send_btn.setEnabled(not active or (armed and not self.source))
        self.banner.setText(f'实体会话：{state} · {"实体增益来自配置" if armed else "未使能运动"}' if active else f'离线预览 · {state} · 不发送实体指令')
        self.info.setText(f'{state} | ready={status.ready if status else "--"} | device time={status.device_time_us if status else "--"} | {err or ""}')
        self.hex.setPlainText(frame.hex(' '))
        for i in range(8):
            s=status.servos[i] if status else None
            vals=[f'S{i+1}',f'{current[i]:.2f}',f'{live_current[i]:.2f}' if armed and live_current else '--',f'{s.position_deg:.2f}' if s else '--',f'{s.velocity_deg_s:.2f}' if s else '--',f'{s.load:.2f}' if s else '--',str(s.temperature) if s else '--',f'0x{s.error:08X}' if s else '--']
            for j,v in enumerate(vals):
                item=self.table.item(i,j)
                if item is None: self.table.setItem(i,j,QTableWidgetItem(v))
                else: item.setText(v)
    def closeEvent(self,event):
        self.stop_preview()
        if self.active_worker():
            self.disconnect(); self.statusBar().showMessage('正在结束串口会话；结束后再次关闭窗口。'); event.ignore()
        else: event.accept()


def main():
    p=argparse.ArgumentParser(description=__doc__); p.add_argument('--matrix',type=Path,default=ROOT/'controller'/'neck_matrix_config.json'); p.add_argument('--preview-mapping',type=Path); args=p.parse_args()
    app=QApplication(sys.argv[:1]); window=Window(args.matrix,args.preview_mapping); window.show(); return app.exec()


if __name__=='__main__': sys.exit(main())
