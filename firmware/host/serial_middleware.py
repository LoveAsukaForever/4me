#!/usr/bin/env python3
"""
PC-side serial middleware (matches team report):
  - Read thread: blocking read, push bytes into a ring buffer, extract text lines.
  - Write thread: blocked on a condition until a line is queued, then send.

Protocol (align with STM32 firmware in this repo):
  - MCU -> PC telemetry lines:  S,<enc>,<delta>,<limits>,T,<tp>,<tv>\\r\\n
  - PC -> MCU command lines:     C,P=<float>,V=<float>\\r\\n

Default: 115200 8N1 (USART1 on F405).
"""

from __future__ import annotations

import argparse
import queue
import re
import threading
import time
from dataclasses import dataclass
from typing import Callable, List, Optional

try:
    import serial
except ImportError as e:
    raise SystemExit(
        "Install pyserial:  pip install pyserial\n"
        f"Import error: {e}"
    ) from e


class LineRingBuffer:
    """
    Bounded byte buffer for incoming serial data (team report: ring buffer for temp data).
    Producer: read thread. Consumer: line extraction in the same thread.
    """

    def __init__(self, capacity: int = 4096) -> None:
        self._buf = bytearray()
        self._cap = capacity
        self._lock = threading.Lock()

    def push(self, data: bytes) -> None:
        with self._lock:
            self._buf.extend(data)
            overflow = len(self._buf) - self._cap
            if overflow > 0:
                del self._buf[:overflow]

    def pop_complete_lines(self) -> List[bytes]:
        """Return list of lines (without \\n\\r); keeps incomplete tail in buffer."""
        lines: List[bytes] = []
        with self._lock:
            while True:
                i = self._buf.find(b"\n")
                if i < 0:
                    break
                raw = bytes(self._buf[:i])
                del self._buf[: i + 1]
                if raw.endswith(b"\r"):
                    raw = raw[:-1]
                lines.append(raw)
        return lines


@dataclass
class Telemetry:
    encoder: int
    delta: int
    limits: int
    target_p: float
    target_v: float


_LINE_RE = re.compile(
    rb"^S,(-?\d+),(-?\d+),(\d+),T,(-?\d+(?:\.\d+)?),(-?\d+(?:\.\d+)?)$"
)


def _parse_telemetry_line(line: bytes) -> Optional[Telemetry]:
    m = _LINE_RE.match(line)
    if not m:
        return None
    enc, d, ls, tp, tv = m.groups()
    return Telemetry(
        encoder=int(enc),
        delta=int(d),
        limits=int(ls),
        target_p=float(tp),
        target_v=float(tv),
    )


class SerialMiddleware:
    def __init__(
        self,
        port: str,
        baud: int = 115200,
        on_telemetry: Optional[Callable[[Telemetry], None]] = None,
        on_raw_rx_line: Optional[Callable[[bytes], None]] = None,
    ) -> None:
        self._ser = serial.Serial(port, baudrate=baud, timeout=None)
        self._on_telemetry = on_telemetry
        self._on_raw_rx_line = on_raw_rx_line
        self._rx_ring = LineRingBuffer(4096)
        self._stop = threading.Event()
        self._tx_queue: "queue.Queue[bytes]" = queue.Queue()
        self._tx_cond = threading.Condition()
        self._rx_thread = threading.Thread(target=self._read_loop, name="serial_rx", daemon=True)
        self._tx_thread = threading.Thread(target=self._write_loop, name="serial_tx", daemon=True)

    def start(self) -> None:
        self._rx_thread.start()
        self._tx_thread.start()

    def stop(self) -> None:
        self._stop.set()
        with self._tx_cond:
            self._tx_cond.notify_all()
        self._rx_thread.join(timeout=2.0)
        self._tx_thread.join(timeout=2.0)
        self._ser.close()

    def send_command(self, position: float, velocity: float) -> None:
        line = f"C,P={position:.3f},V={velocity:.3f}\r\n".encode("ascii")
        self._tx_queue.put(line)
        with self._tx_cond:
            self._tx_cond.notify()

    def send_raw(self, data: bytes) -> None:
        self._tx_queue.put(data)
        with self._tx_cond:
            self._tx_cond.notify()

    def _read_loop(self) -> None:
        while not self._stop.is_set():
            n = self._ser.in_waiting or 1
            chunk = self._ser.read(n)
            if not chunk:
                continue
            self._rx_ring.push(chunk)
            for line in self._rx_ring.pop_complete_lines():
                self._handle_line(line)

    def _handle_line(self, line: bytes) -> None:
        if self._on_raw_rx_line:
            self._on_raw_rx_line(line)
        t = _parse_telemetry_line(line)
        if t is not None and self._on_telemetry:
            self._on_telemetry(t)

    def _write_loop(self) -> None:
        while not self._stop.is_set():
            item: Optional[bytes] = None
            with self._tx_cond:
                while not self._stop.is_set() and self._tx_queue.empty():
                    self._tx_cond.wait(timeout=0.2)
                if self._stop.is_set():
                    break
                try:
                    item = self._tx_queue.get_nowait()
                except queue.Empty:
                    continue
            self._ser.write(item)
            self._ser.flush()


def main() -> None:
    ap = argparse.ArgumentParser(description="Serial middleware test (STM32 F405 <-> PC)")
    ap.add_argument("port", help="COM port, e.g. COM3 or /dev/ttyUSB0")
    ap.add_argument("--baud", type=int, default=115200)
    args = ap.parse_args()

    def on_tel(t: Telemetry) -> None:
        print(
            f"[tel] enc={t.encoder} d={t.delta} ls={t.limits} "
            f"Tp={t.target_p:.2f} Tv={t.target_v:.2f}"
        )

    mw = SerialMiddleware(args.port, baud=args.baud, on_telemetry=on_tel)
    mw.start()
    print("Reading telemetry. Sending test command in 1s...")
    time.sleep(1.0)
    mw.send_command(120.0, 35.0)
    try:
        while True:
            time.sleep(0.5)
    except KeyboardInterrupt:
        pass
    mw.stop()


if __name__ == "__main__":
    main()
