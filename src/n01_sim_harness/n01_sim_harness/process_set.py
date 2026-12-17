"""Manage launched process groups and their log streams."""
import os
import signal
import subprocess
import time


class ProcessSet:
    def __init__(self, env, log_dir):
        self.env = env
        self.log_dir = log_dir
        self.items = []

    def start(self, name, argv):
        stream = (self.log_dir / (name + ".log")).open("w", encoding="utf-8")
        try:
            process = subprocess.Popen(argv, env=self.env, stdout=stream,
                                       stderr=subprocess.STDOUT, start_new_session=True, text=True)
        except BaseException:
            stream.close()
            raise
        self.items.append((name, process, stream))
        return process

    def assert_alive(self):
        failed = [(n, p.returncode) for n, p, _ in self.items if p.poll() is not None]
        if failed:
            raise RuntimeError("ROS process exited early: " + repr(failed))

    def close(self):
        try:
            for sig, timeout in ((signal.SIGINT, 8), (signal.SIGTERM, 3), (signal.SIGKILL, 2)):
                for _, process, _ in reversed(self.items):
                    try:
                        os.killpg(process.pid, sig)
                    except ProcessLookupError:
                        pass
                deadline = time.monotonic() + timeout
                while self.live_groups() and time.monotonic() < deadline:
                    time.sleep(0.05)
                if not self.live_groups():
                    return
        finally:
            for _, _, stream in self.items:
                stream.close()

    def live_groups(self):
        leftovers = []
        for name, process, _ in self.items:
            process.poll()
            try:
                os.killpg(process.pid, 0)
                leftovers.append((name, process.pid))
            except ProcessLookupError:
                pass
        return leftovers
