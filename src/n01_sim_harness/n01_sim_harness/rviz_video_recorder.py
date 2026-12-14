"""Configure RViz and record its X11 display region with scoped process ownership."""
import os
from pathlib import Path
import re
import signal
import subprocess
from tempfile import TemporaryDirectory
import time

import yaml

from .process_set import ProcessSet
from .rviz_config import WINDOW_HEIGHT, WINDOW_WIDTH, generate_rviz_config
from .urdf_assets import load_r2_urdf, load_r3_urdf

_CAPTURE_FRAME_RATE = 20
_XAUTHORITY = Path("/run/user/1000/gdm/Xauthority")


class Rviz3DRecorder:
    def __init__(self, r3_names: list[str], output_mp4: Path, *, env=None, start_ego_publisher=True):
        self.r3_names = list(dict.fromkeys(r3_names))
        for name in self.r3_names:
            if not re.fullmatch(r"[A-Za-z_][A-Za-z_0-9]*", name):
                raise ValueError(f"R3 name must be a valid ROS namespace: {name!r}")
        self.output_mp4 = output_mp4.resolve()
        self.start_ego_publisher = start_ego_publisher
        display_env = (os.environ if env is None else env).copy()
        display_env.setdefault("DISPLAY", ":0")
        if _XAUTHORITY.is_file():
            display_env.setdefault("XAUTHORITY", str(_XAUTHORITY))
        self.processes = ProcessSet(display_env, self.output_mp4.parent)
        self._temp = None
        self._ffmpeg = None

    def __enter__(self):
        self.start()
        return self

    def __exit__(self, exc_type, exc, traceback):
        self.stop()

    def _start_robot(self, namespace, urdf):
        node = f"/{namespace}/robot_state_publisher" if namespace else "/robot_state_publisher"
        params = {"robot_description": urdf, "frame_prefix": f"{namespace}/" if namespace else ""}
        log_name = f"r3_{namespace}" if namespace else "ego"
        params_path = Path(self._temp.name) / f"{log_name}_robot.yaml"
        params_path.write_text(yaml.safe_dump({node: {"ros__parameters": params}}), encoding="utf-8")
        command = ["ros2", "run", "robot_state_publisher", "robot_state_publisher",
                   "--ros-args", "--params-file", str(params_path)]
        if namespace:
            command.extend(["-r", f"__ns:=/{namespace}"])
        self.processes.start(f"{log_name}_robot", command)

    def _xdotool(self, *args, check=True):
        return subprocess.run(["xdotool", *args], env=self.processes.env,
                              capture_output=True, text=True, check=check, timeout=5)

    def _window(self, pid):
        deadline = time.monotonic() + 25
        while time.monotonic() < deadline:
            self.assert_alive()
            search = self._xdotool("search", "--onlyvisible", "--all", "--pid", str(pid),
                                   "--name", "RViz", check=False)
            if search.returncode == 0 and search.stdout.strip():
                return search.stdout.splitlines()[0]
            time.sleep(0.15)
        raise RuntimeError("RViz did not open a visible X11 window")

    def _capture_region(self, window, disp_w, disp_h, target_geometry):
        geometry = self._xdotool("getwindowgeometry", "--shell", window, check=False)
        x, y, width, height = target_geometry
        if geometry.returncode == 0:
            values = dict(line.split("=", 1) for line in geometry.stdout.splitlines() if "=" in line)
            try:
                x, y, width, height = (int(values[key]) for key in ("X", "Y", "WIDTH", "HEIGHT"))
            except (KeyError, ValueError):
                pass  # Use the requested geometry when xdotool cannot report the realized geometry.

        min_width, min_height = min(320, disp_w), min(240, disp_h)
        x = max(0, min(x, disp_w - min_width))
        y = max(0, min(y, disp_h - min_height))
        width = max(min_width, min(width, disp_w - x))
        height = max(min_height, min(height, disp_h - y))
        return x, y, width - width % 2, height - height % 2

    def start(self):
        if self._temp is not None:
            raise RuntimeError("RViz recorder is already running")
        if self.processes.live_groups():
            raise RuntimeError("the previous RViz recorder still has live process groups")
        self.processes.items.clear()
        self.output_mp4.parent.mkdir(parents=True, exist_ok=True)
        self._temp = TemporaryDirectory(prefix="n01_rviz_")
        try:
            display_geometry = self._xdotool("getdisplaygeometry").stdout.strip()
            try:
                disp_w, disp_h = map(int, display_geometry.split())
            except ValueError as exc:
                raise RuntimeError(f"Invalid X11 display geometry: {display_geometry!r}") from exc
            if min(disp_w, disp_h) < 2:
                raise RuntimeError(f"X11 display is too small to record: {display_geometry!r}")
            target_w = min(WINDOW_WIDTH, max(640, disp_w - 40))
            target_h = min(WINDOW_HEIGHT, max(480, disp_h - 80))
            target_w -= target_w % 2
            target_h -= target_h % 2
            target_x, target_y = 0, 32
            config = generate_rviz_config(self.r3_names, self.output_mp4.with_suffix(".rviz"),
                                          width=target_w, height=target_h, x=target_x, y=target_y)
            # live_scan.launch.py leaves ego state publication to the harness.
            if self.start_ego_publisher:
                self._start_robot("", load_r2_urdf())
            for name in self.r3_names:
                self._start_robot(name, load_r3_urdf())
            self.processes.start("scene_3d", ["ros2", "run", "n01_sim_harness", "n01_sim_scene_3d"])
            rviz = self.processes.start("rviz_3d", ["rviz2", "-d", str(config)])
            window = self._window(rviz.pid)
            self._xdotool("windowmove", window, str(target_x), str(target_y), check=False)
            self._xdotool("windowsize", window, str(target_w), str(target_h), check=False)
            self._xdotool("windowraise", window, check=False)
            time.sleep(0.5)
            x, y, width, height = self._capture_region(
                window, disp_w, disp_h, (target_x, target_y, target_w, target_h),
            )
            display = self.processes.env["DISPLAY"]
            self._ffmpeg = self.processes.start("ffmpeg", [
                "ffmpeg", "-hide_banner", "-loglevel", "warning", "-nostdin", "-y",
                "-stats_period", "0.25", "-progress", "pipe:1", "-f", "x11grab",
                "-framerate", str(_CAPTURE_FRAME_RATE), "-draw_mouse", "0",
                "-video_size", f"{width}x{height}", "-i", f"{display}+{x},{y}",
                "-c:v", "libx264", "-preset", "ultrafast", "-crf", "23", "-pix_fmt", "yuv420p",
                "-movflags", "+faststart", str(self.output_mp4),
            ])
            self._wait_for_capture()
        except (subprocess.CalledProcessError, subprocess.TimeoutExpired) as exc:
            self.stop()
            detail = (exc.stderr or str(exc)).strip()
            raise RuntimeError(f"X11 recorder setup failed: {detail}") from exc
        except BaseException:
            self.stop()
            raise

    def _wait_for_capture(self):
        log = self.output_mp4.parent / "ffmpeg.log"
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline:
            self.assert_alive()
            progress = log.read_text(encoding="utf-8", errors="replace")
            if re.search(r"^frame=[1-9][0-9]*$", progress, re.MULTILINE):
                return
            time.sleep(0.10)
        raise RuntimeError(f"ffmpeg did not begin recording; see {log}")

    def assert_alive(self):
        try:
            self.processes.assert_alive()
        except RuntimeError as exc:
            raise RuntimeError(f"{exc}. See logs in {self.processes.log_dir}") from exc

    def stop(self):
        if self._temp is None:
            return
        try:
            if self._ffmpeg is not None and self._ffmpeg.poll() is None:
                try:
                    os.killpg(self._ffmpeg.pid, signal.SIGINT)
                    self._ffmpeg.wait(timeout=8)
                except (ProcessLookupError, subprocess.TimeoutExpired):
                    pass  # ProcessSet escalates if the encoder did not stop.
        finally:
            try:
                self.processes.close()
            finally:
                self._temp.cleanup()
                self._temp = self._ffmpeg = None
