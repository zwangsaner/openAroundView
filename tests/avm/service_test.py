"""Run the actual service and client in separate processes on an ephemeral port."""
import os
import subprocess
import sys


def main():
    with subprocess.Popen(
        [sys.argv[1], "--listen", "127.0.0.1:0"],
        stdout=subprocess.PIPE,
        text=True,
        env={**os.environ, "OSV_AVM_BACKEND": "cpu"},
    ) as service:
        try:
            prefix = "Listening on "
            ready = service.stdout.readline().strip()
            if not ready.startswith(prefix):
                raise RuntimeError("AVM service did not start")
            subprocess.run([sys.argv[2], ready[len(prefix):]], check=True, timeout=20)
        finally:
            service.terminate()


if __name__ == "__main__":
    main()
