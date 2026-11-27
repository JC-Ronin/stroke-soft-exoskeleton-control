from __future__ import annotations

import struct
import threading
import time
from dataclasses import dataclass
from typing import Callable, Optional

import numpy as np
import serial


FrameCallback = Callable[["InsoleFrame"], None]


@dataclass
class InsoleFeatures:
    grf: float
    row_sums: np.ndarray
    toe_sum: float
    heel_sum: float
    cop_y: float

    def as_array(self) -> np.ndarray:
        """Return [grf, 16 row sums, toe_sum, heel_sum, cop_y]."""
        return np.concatenate(
            (
                np.array([self.grf], dtype=float),
                self.row_sums.astype(float),
                np.array([self.toe_sum, self.heel_sum, self.cop_y], dtype=float),
            )
        )


@dataclass
class InsoleFrame:
    foot: str
    elapsed_t: float
    matrix: np.ndarray
    features: InsoleFeatures


def reorder_pressure_matrix(pressure_data: np.ndarray, foot: str) -> np.ndarray:
    """Convert raw 4x28 packet data to the existing 16x7 insole matrix layout."""
    transposed = pressure_data.T
    flattened = transposed.flatten(order="F")
    reshaped = flattened.reshape((7, 16), order="F")
    flip_lr = np.fliplr(reshaped)
    matrix = flip_lr.T

    matrix = np.flipud(matrix)
    if foot == "left":
        matrix = np.fliplr(matrix)
    return matrix


def calculate_features(matrix: np.ndarray, toe_rows: int = 4, heel_rows: int = 4) -> InsoleFeatures:
    """Return GRF, per-row sums, toe/heel sums, and reverse-index weighted COP-Y."""
    row_sums = np.sum(matrix, axis=1).astype(float)
    grf = float(np.sum(row_sums))

    row_count = len(row_sums)
    if toe_rows <= 0 or heel_rows <= 0:
        raise ValueError("toe_rows and heel_rows must be positive")
    if toe_rows > row_count or heel_rows > row_count:
        raise ValueError("toe_rows and heel_rows must not exceed matrix row count")

    heel_sum = float(np.sum(row_sums[-heel_rows:]))
    toe_sum = float(np.sum(row_sums[:toe_rows]))

    if grf > 0:
        reverse_row_index = np.arange(matrix.shape[0], 0, -1, dtype=float)
        cop_y = float(np.sum(row_sums * reverse_row_index) / grf)
    else:
        cop_y = 0.0

    return InsoleFeatures(
        grf=grf,
        row_sums=row_sums,
        toe_sum=toe_sum,
        heel_sum=heel_sum,
        cop_y=cop_y,
    )


class InsoleSerialReader:
    """Read one insole serial stream and emit parsed frames."""

    def __init__(
        self,
        port: str,
        foot: str,
        baudrate: int = 460800,
        timeout: float = 1.0,
        toe_rows: int = 4,
        heel_rows: int = 4,
        on_frame: Optional[FrameCallback] = None,
    ) -> None:
        if foot not in {"left", "right"}:
            raise ValueError("foot must be 'left' or 'right'")

        self.port = port
        self.foot = foot
        self.baudrate = baudrate
        self.timeout = timeout
        self.toe_rows = toe_rows
        self.heel_rows = heel_rows
        self.on_frame = on_frame

        self.ser: Optional[serial.Serial] = None
        self.thread: Optional[threading.Thread] = None
        self.running = False
        self.start_t = 0.0
        self.prev_seq: Optional[int] = None
        self.pressure_data = np.zeros((4, 28), dtype=np.uint16)
        self.latest_frame: Optional[InsoleFrame] = None
        self.lock = threading.Lock()

    def start(self) -> None:
        self.ser = serial.Serial(self.port, self.baudrate, timeout=self.timeout)
        self.ser.flush()
        self.start_t = time.time()
        self.running = True
        self.thread = threading.Thread(target=self._run, name=f"Insole-{self.foot}", daemon=True)
        self.thread.start()

    def stop(self) -> None:
        self.running = False
        if self.thread and self.thread.is_alive():
            self.thread.join(timeout=2.0)
        if self.ser and self.ser.is_open:
            self.ser.close()

    def get_latest_frame(self) -> Optional[InsoleFrame]:
        with self.lock:
            return self.latest_frame

    def _emit_frame(self) -> None:
        matrix = reorder_pressure_matrix(self.pressure_data, self.foot)
        features = calculate_features(matrix, toe_rows=self.toe_rows, heel_rows=self.heel_rows)
        frame = InsoleFrame(
            foot=self.foot,
            elapsed_t=time.time() - self.start_t,
            matrix=matrix.copy(),
            features=features,
        )

        with self.lock:
            self.latest_frame = frame

        if self.on_frame:
            self.on_frame(frame)

    def _run(self) -> None:
        assert self.ser is not None

        while self.running:
            first = self.ser.read(1)
            if len(first) == 0 or first[0] != 60:
                continue

            header = self.ser.read(2)
            if len(header) != 2 or header[0] != 0xAA or header[1] != 0x55:
                continue

            meta = self.ser.read(2)
            if len(meta) != 2:
                continue

            area = meta[0]
            seq = meta[1]
            if self.prev_seq is not None and seq != self.prev_seq:
                self._emit_frame()

            payload = self.ser.read(56)
            if len(payload) != 56:
                continue

            row = area - 65
            if 0 <= row <= 3:
                self.pressure_data[row] = struct.unpack("<28H", payload)

            self.prev_seq = seq
