"""Quantized encoder fixtures for offline UI and model validation."""
import math
from pathlib import Path
from model import RECORD


def generate(path, mode="step", taus=(0.18, 0.32), gains=(2400, -1900)):
    state = [0.0, 0.0]
    position = [0.0, 0.0]
    previous = [0, 0]
    records = []
    for time_ms in range(10, 14001, 10):
        interval_start = time_ms-10
        elapsed = interval_start-1000
        if mode == "multistep":
            stage = (interval_start - 2000) // 2000
            duty = (400, 800, 300, 600)[stage] if 0 <= stage < 4 else 0
        elif 0 <= elapsed < 10000:
            duty = 800 if mode == "step" else int(800*elapsed/10000)
        else:
            duty = 0
        deltas, counts = [], []
        for motor in range(2):
            tau, target = taus[motor], gains[motor]*duty/1000
            decay = math.exp(-0.01/tau)
            average = target + (state[motor]-target)*tau/0.01*(1-decay)
            position[motor] += average*0.01
            state[motor] = target+(state[motor]-target)*decay
            count = round(position[motor])
            deltas.append(count-previous[motor])
            counts.append(count % 65536)
            previous[motor] = count
        records.append(RECORD.pack(time_ms, 10, duty, duty, *deltas, *counts))
    Path(path).write_bytes(b"".join(records))

