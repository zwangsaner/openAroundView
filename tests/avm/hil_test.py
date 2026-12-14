"""Run the actual HIL sender, board service and display client over two TCP sockets."""
import hashlib
import json
import os
from pathlib import Path
import struct
import subprocess
import sys
import tempfile
import time

from board_stream_test import fixture


def publish(directory, rig, seq):
    # Alternate the gear and each camera's luma together to expose stale frame reuse.
    metadata = dict(session="test", rig=rig, width=320, height=180, ref=[[seq, 30]] * 4,
                    seq=seq, epoch=seq // 3, time=seq / 30, timeMs=time.time_ns() // 1_000_000,
                    sourceUs=time.monotonic_ns() // 1000, speedKmh=4,
                    gear="R" if seq % 2 else "D", steering=8, turn=0,
                    sonar=[-1] * 8, blind=[-1, -1])
    header = json.dumps(metadata).encode()
    temp = directory / "writing.rgb"
    with temp.open("wb") as output:
        output.write(struct.pack("<8sI", b"OSVLIVE1", len(header)))
        output.write(header)
        for i in range(4):
            output.write(bytes([45 + 40 * i + 10 * (seq % 2)]) * (320 * 180 * 3))
    temp.replace(directory / "latest.rgb")


def main():
    service, sender, client = sys.argv[1:]
    with tempfile.TemporaryDirectory() as tmp:
        directory = Path(tmp)
        fixture(directory)
        calibration = directory / "calibration.json"
        rig = hashlib.sha256(calibration.read_bytes()).hexdigest()
        children = []
        try:
            board = subprocess.Popen(
                [service, "--listen", "127.0.0.1:0", "--sensor-listen", "127.0.0.1:0",
                 "--calibration", calibration, "--once", "--fps", "30"],
                stdout=subprocess.PIPE, text=True, env={**os.environ, "OSV_AVM_BACKEND": "cpu"})
            children.append(board)
            sensors, display = (board.stdout.readline().split()[-1] for _ in range(2))
            source = subprocess.Popen([sender, "--target", sensors, "--live-dir", tmp,
                                       "--calibration", calibration, "--frames", "8", "--uplink", "nv12"])
            children.append(source)
            children.append(subprocess.Popen([client, display, calibration, "--hil"]))
            for seq in range(1, 380):
                if any(p.poll() is not None for p in children):
                    break
                publish(directory, rig, seq)
                time.sleep(1 / 30)
            for p in reversed(children):
                if p.wait(timeout=4):
                    raise subprocess.CalledProcessError(p.returncode, p.args)
            report = board.stdout.read()
            if "Sensor groups=8 " not in report or "VDEC=0 " not in report:
                raise RuntimeError(report)
        finally:
            for p in reversed(children):
                if p.poll() is None:
                    p.kill()
                p.wait()


if __name__ == "__main__":
    main()
