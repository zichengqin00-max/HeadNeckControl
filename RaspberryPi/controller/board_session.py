"""Single-owner, explicit read-only board initialization. No motion or mode changes."""
import math
import time
from .board_feedback import (SUBCOMMAND_CMD, SUB_GET_PARAMS, SUB_GET_CALI_FLAG,
                             decode_parameter_reply, decode_flag_reply)


class BoardSession:
    def __init__(self, transport, *, timeout=1.5, clock=time.monotonic):
        if not math.isfinite(timeout) or timeout <= 0:
            raise ValueError('invalid query timeout')
        self.transport = transport
        self.timeout = timeout
        self.clock = clock
        self.parameters = ()
        self.calibration_flag = None
        self._attempted = False

    def initialize(self):
        """One attempt per fresh session. No automatic retry or writes to calibration."""
        if self._attempted or not self.transport.connected:
            raise RuntimeError('fresh connected session required')
        self._attempted = True
        try:
            # Drain currently buffered frames; any unexpected CMD=2 is ambiguous.
            if any(item.frame.cmd == SUBCOMMAND_CMD for item in self.transport.poll()):
                raise RuntimeError('unexpected pending subcommand reply')
            params = tuple(self._query(ch) for ch in range(1, 9))
            flag = self._query(None)
            self.parameters, self.calibration_flag = params, flag
            return params, flag
        except Exception:
            self.parameters, self.calibration_flag = (), None
            self.transport.close()
            raise

    def _query(self, channel):
        self.transport.send_read_query(channel=channel)
        deadline = self.clock() + self.timeout
        expected = SUB_GET_CALI_FLAG if channel is None else SUB_GET_PARAMS
        while self.clock() < deadline:
            replies = [item.frame for item in self.transport.poll()
                       if item.frame.cmd == SUBCOMMAND_CMD]
            if not replies:
                continue
            if len(replies) != 1 or not replies[0].payload or replies[0].payload[0] != expected:
                raise RuntimeError('ambiguous/unexpected subcommand reply')
            if self.clock() >= deadline:
                break
            return (decode_flag_reply(replies[0]) if channel is None
                    else decode_parameter_reply(replies[0], channel))
        raise TimeoutError(f'board query timed out: channel={channel}')
