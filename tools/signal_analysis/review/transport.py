"""One outstanding sample. The tracker never waits for an analysis or reads a result."""

import json
import mmap
import os
import socket
import subprocess
import sys
import time

UPPER = (370, 610, 3)
PAINT = (210, 1150, 3)
OFFSET = 370 * 610 * 3
SIZE = OFFSET + 210 * 1150 * 3


class Channel:
    def __init__(self):
        self.closed = False
        self.sock = self.proc = self.buf = None
        self.started = time.monotonic_ns() * 1e-9
        self.busy = True
        self.last = 0.0
        self.skipped = 0
        self.slow = 0

    def start(self):
        import numpy as np

        fd = os.memfd_create("signal-review", os.MFD_CLOEXEC)
        try:
            os.ftruncate(fd, SIZE)
            self.buf = mmap.mmap(fd, SIZE)
            self.upper = np.ndarray(UPPER, dtype=np.uint8, buffer=self.buf)
            self.paint = np.ndarray(
                PAINT, dtype=np.uint8, buffer=self.buf, offset=OFFSET
            )
            self.sock, child = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
            self.sock.setblocking(False)
            with child:
                self.proc = subprocess.Popen(
                    [
                        sys.executable,
                        "-m",
                        "tools.signal_analysis.review.worker",
                        str(child.fileno()),
                        str(fd),
                    ],
                    pass_fds=(child.fileno(), fd),
                    stdin=subprocess.DEVNULL,
                )
        finally:
            os.close(fd)

    def close(self):
        self.closed = True
        if self.sock is not None:
            self.sock.close()
            self.sock = None
        if self.buf is not None:
            self.upper = self.paint = None
            self.buf.close()
            self.buf = None
        if self.proc is not None:
            if self.proc.poll() is None:
                try:
                    self.proc.terminate()
                except ProcessLookupError:
                    pass
            self.proc = None

    def offer(self, rgb, record, stopped):
        if self.closed:
            return
        now = time.monotonic_ns() * 1e-9
        if self.proc is None:
            self.start()
            self.started = now
            return
        if self.busy:
            try:
                ack = self.sock.recv(1)
            except BlockingIOError:
                self.skipped += 1
                if now - self.started > 8:
                    self.close()
                return
            if ack != b"+":
                self.close()
                return
            self.busy = False
        if (
            not 0 <= now - record["timestamp_eof"] * 1e-9 < 0.16
            or now - self.last < 0.041
        ):
            self.skipped += 1
            return
        tracks = [
            dict(box=q["box"], raw=q.get("evidence", {}).get("raw", "unknown"))
            for q in record["tracks"][:20]
            if q.get("age") == 0 and q.get("observations", 0) >= 3
        ]
        info = json.dumps(
            [
                record["session"],
                record["timestamp_eof"],
                record["frame_id"],
                stopped,
                tracks,
                self.skipped,
            ],
            allow_nan=False,
        ).encode()
        if len(info) > 4096:
            return
        self.upper[:] = rgb[60:430, 400:1010]
        if stopped:
            self.paint[:] = rgb[515:725, 100:1250]
        self.sock.send(info)
        self.busy = True
        self.last = self.started = now
        self.slow = self.slow + 1 if time.monotonic_ns() * 1e-9 - now > 0.005 else 0
        if self.slow >= 3:
            self.close()
