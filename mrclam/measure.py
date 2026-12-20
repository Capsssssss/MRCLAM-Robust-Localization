"""Run exactly one robot / method in a fresh interpreter, without plotting."""

import gc
import json
import os
import sys
import threading
import time
from pathlib import Path

from .data import load
from .pf import DEFAULT_COUNT
from .replay import replay_path

MIB = 1024**2
INTERVAL = .010


def rss_reader():
    """Return a function reading the current process resident set in bytes."""
    if sys.platform == "win32":
        import ctypes as ct
        from ctypes import wintypes

        class Counters(ct.Structure):
            _fields_ = [("cb", wintypes.DWORD), ("faults", wintypes.DWORD),
                        ("peak", ct.c_size_t), ("working", ct.c_size_t),
                        ("remaining", ct.c_size_t * 6)]

        current = ct.windll.kernel32.GetCurrentProcess
        current.restype = wintypes.HANDLE
        handle = current()
        info = ct.windll.psapi.GetProcessMemoryInfo
        info.argtypes = [wintypes.HANDLE, ct.POINTER(Counters), wintypes.DWORD]
        counters = Counters()
        counters.cb = ct.sizeof(counters)

        def read():
            if not info(handle, ct.byref(counters), counters.cb):
                raise ct.WinError()
            return counters.working

        return read
    if sys.platform.startswith("linux"):
        page = os.sysconf("SC_PAGE_SIZE")

        def read():
            return int(Path("/proc/self/statm").read_text().split()[1]) * page

        return read
    try:
        import psutil
    except ImportError as exc:
        raise RuntimeError("Install psutil for RSS measurements on this platform") from exc
    process = psutil.Process()
    return lambda: process.memory_info().rss


def measure(source, dataset, robot, method, seed):
    recording = load(source, robot)
    read = rss_reader()
    gc.collect()
    stop = threading.Event()
    observations = []
    errors = []

    def sample():
        try:
            while not stop.wait(INTERVAL):
                observations.append(read())
        except Exception as exc:
            errors.append(exc)

    monitor = threading.Thread(target=sample, daemon=True)
    monitor.start()
    try:
        baseline = read()
        start = time.perf_counter()
        cpu = time.process_time()
        xy, error, metrics = replay_path(recording, method, particles=DEFAULT_COUNT, seed=seed)
        cpu = time.process_time() - cpu
        elapsed = time.perf_counter() - start
    finally:
        stop.set()
        monitor.join()
    if errors:
        raise errors[0]
    # Keep replay outputs alive until the final reading. Exclude the loading peak.
    peak = max(baseline, read(), max(observations, default=0))
    steps = len(recording.controls)
    return dict(dataset=dataset, robot=robot, **metrics, steps=steps,
                duration_s=float(recording.controls[-1, 0]),
                particles=DEFAULT_COUNT if method == "pf" else "",
                seed=seed if method == "pf" else "",
                wall_s=elapsed, cpu_s=cpu, ms_per_1k=elapsed * 1e6 / steps,
                baseline_mib=baseline / MIB, peak_mib=peak / MIB,
                extra_mib=(peak - baseline) / MIB, rss_reads=len(observations) + 2)


if __name__ == "__main__":
    _, source, dataset, robot, method, seed = sys.argv
    print(json.dumps(measure(source, int(dataset), int(robot), method, int(seed)),
                     allow_nan=False))
