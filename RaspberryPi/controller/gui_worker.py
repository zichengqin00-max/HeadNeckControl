"""Single serial owner for GUI. Never starts or arms on import.
Monitor mode never writes. Live mode accepts explicitly authorized XYZ only.
"""
import threading
import time
from .serial_transport import SerialTransport
from .live_motion import LiveMotion


class BoardWorker:
    def __init__(self, device, *, mapping=None, profile=None, mapper=None,
                 transport_factory=SerialTransport):
        if (mapping is None) != (profile is None):
            raise ValueError('mapping and profile must be supplied together')
        self.device, self.mapping, self.profile = device, mapping, profile
        self.mapper, self.factory = mapper, transport_factory
        self.lock = threading.Lock()
        self.cancel = threading.Event()
        self.thread = None
        self.state = 'idle'
        self.status = self.current = self.error = None
        self.arm_requested = False
        self.pending = None
        self.heartbeat = time.monotonic()
        self.exit_mode = False

    def _publish(self, **fields):
        with self.lock:
            for name, value in fields.items():
                setattr(self, name, value)

    def snapshot(self):
        with self.lock:
            return self.state, self.status, self.current, self.error

    def start(self):
        if self.thread is not None:
            raise RuntimeError('create a fresh worker for reconnect')
        self._publish(state='connecting')
        self.thread = threading.Thread(target=self._run, daemon=False)
        self.thread.start()

    def request_arm(self):
        with self.lock:
            if self.state != 'initialized' or self.cancel.is_set():
                raise RuntimeError('initialize live session first')
            self.arm_requested = True
            self.state = 'arming'

    def set_pose(self, pose):
        with self.lock:
            if self.state != 'armed' or self.cancel.is_set():
                raise RuntimeError('not armed')
            self.pending = tuple(pose)

    def pulse(self):
        with self.lock:
            self.heartbeat = time.monotonic()

    def stop(self, *, exit_mode=False):
        with self.lock:
            self.exit_mode = bool(exit_mode)
            self.pending = None
            self.cancel.set()

    def _run(self):
        transport = live = None
        failed = False
        try:
            transport = self.factory(self.device, timeout=.005)
            if self.mapping is None:
                transport.connect()
                self._publish(state='monitoring')
            else:
                live = LiveMotion.from_files(transport, self.mapping, self.profile)
                live.initialize()
                self._publish(state='initialized')
            while not self.cancel.is_set():
                start = time.monotonic()
                with self.lock:
                    arm = self.arm_requested
                    self.arm_requested = False
                    pose, self.pending = self.pending, None
                    age = start-self.heartbeat
                if arm:
                    if age > .5 or self.cancel.is_set():
                        raise RuntimeError('GUI heartbeat expired before arm')
                    live.arm()
                    self._publish(state='armed', current=live.current)
                    continue
                if live is not None and live.armed:
                    if age > .5:
                        raise RuntimeError('GUI heartbeat expired')
                    if self.cancel.is_set():
                        break
                    if pose is not None:
                        live.set_pose(pose, self.mapper)
                    if self.cancel.is_set():
                        break
                    status, current = live.tick()
                    self._publish(status=status, current=current)
                else:
                    transport.poll()
                    self._publish(status=transport.board_status if transport.status_frame_fresh(.5) else None)
                self.cancel.wait(max(0, .02-(time.monotonic()-start)))
        except Exception as exc:
            failed = True
            self._publish(state='fault', error=str(exc), status=None)
        finally:
            try:
                if live is not None:
                    live.close(exit_mode=self.exit_mode and not failed)
                elif transport is not None:
                    transport.close()
            except Exception as exc:
                failed = True
                self._publish(state='fault', error=str(exc), status=None)
            if not failed:
                self._publish(state='stopped', status=None)
