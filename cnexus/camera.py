from pathlib import Path
from ros_environment import RosEnvironment
from typing import Any, ClassVar, Dict, List, Optional, TextIO, Tuple
import argparse
import os
import shlex
import signal
import subprocess
import sys
import time


class CameraLauncher:
    """
    Runs a RealSense camera for one robot until SIGTERM (as systemd stops a job) or Ctrl-C, publishing color as
    ``/<robot>/rgb``, depth aligned to color as ``/<robot>/depth`` (16UC1, millimetres) and the color intrinsics,
    which aligned depth shares, as ``/<robot>/camera_info``. It streams 848x480 at 15 fps, the D455's widest
    480-line color mode, or 640x480 on a USB 2.0 link, which cannot carry that. Beside it runs ``brightness.py``,
    which warns when color frames are overexposed; the camera keeps running whatever happens to that check.
    Color uses auto-exposure, or a fixed exposure with auto-exposure off.
    Uses only the standard library and Python 3.8, as it runs on the robot's system Python.

    Attributes:
        robot: The robot's name in its topics, e.g. ``"Go2"``.
        workspace: The colcon workspace this checkout is built in, whose ``install/setup.bash`` is sourced last.
        setups: Setup scripts sourced first, in order, e.g. the robot's ROS distribution.
        domain: The ROS domain it publishes on.
        dds_config: A CycloneDDS configuration in this repository, relative to it; None for DDS's defaults.
        usb_devices: Where the kernel lists USB devices, to read the camera's link speed.
        output: Where the launcher reports.
        stop_wait: Seconds the camera, and then the brightness check, get to stop before being killed.
        python: The robot's system Python, which runs the brightness check with the robot's ROS.
        exposure: The color camera's fixed exposure, in units of 0.1 ms; None for auto-exposure.
        stopping: Whether a stop was asked for.
        process: The running camera; None before it starts.
        check: The running brightness check; None before it starts.
        check_ended: Whether the brightness check's own exit has been reported.
    """

    vendor: ClassVar[str] = "8086"  # Intel
    usb3_mbps: ClassVar[int] = 5000
    height: ClassVar[int] = 480
    fps: ClassVar[float] = 15.0
    # ros2 returns the signal's number (SIGINT, 2) when the one interrupt it was sent stops it
    stopped_codes: ClassVar[Tuple[int, ...]] = (0, int(signal.SIGINT))

    robot: str
    workspace: Path
    setups: List[Path]
    domain: str
    dds_config: Optional[Path]
    usb_devices: Path
    output: TextIO
    stop_wait: float
    python: str
    exposure: Optional[int]
    stopping: bool
    process: Optional[subprocess.Popen]
    check: Optional[subprocess.Popen]
    check_ended: bool

    def __init__(self, robot: str, workspace: Path, setups: List[Path], domain: str, dds_config: Optional[Path],
                 usb_devices: Path, output: TextIO, stop_wait: float, python: str, exposure: Optional[int]):
        self.robot = robot
        self.workspace = workspace
        self.setups = setups
        self.domain = domain
        self.dds_config = dds_config
        self.usb_devices = usb_devices
        self.output = output
        self.stop_wait = stop_wait
        self.python = python
        self.exposure = exposure
        self.stopping = False
        self.process = None
        self.check = None
        self.check_ended = False

    def report(self, text: str) -> None:
        """Writes one line of the launcher's report."""
        self.output.write(text + "\n")
        self.output.flush()

    def width(self) -> int:
        """Returns the width to stream: 640 if an Intel device sits on a USB 2.0 link, else 848."""
        for device in sorted(self.usb_devices.iterdir()):
            try:
                vendor = (device / "idVendor").read_text().strip()
                speed = int((device / "speed").read_text().strip())
            except (OSError, ValueError):
                continue
            if vendor == self.vendor and speed < self.usb3_mbps:
                self.report(f"RealSense on USB 2.0 ({speed} Mb/s): streaming 640x{self.height}")
                return 640
        return 848

    def ros_steps(self) -> List[str]:
        """Returns the shell steps that set up the robot's ROS: its setup scripts, then the domain and DDS."""
        steps = [f"source {shlex.quote(str(setup))}" for setup in self.setups]
        steps.append(f"source {shlex.quote(str(self.workspace / 'install/setup.bash'))}")
        exports = [f"ROS_DOMAIN_ID={shlex.quote(self.domain)}", "RMW_IMPLEMENTATION=rmw_cyclonedds_cpp"]
        if self.dds_config is not None:
            repo = Path(__file__).resolve().parents[1]
            exports.append(f"CYCLONEDDS_URI=file://{shlex.quote(str(repo / self.dds_config))}")
        steps.append("export " + " ".join(exports))
        return steps

    def check_argv(self) -> List[str]:
        """Returns the command that runs the brightness check on the robot's color topic."""
        check = [self.python, str(Path(__file__).resolve().parent / "brightness.py"), "--topic", f"/{self.robot}/rgb"]
        steps = self.ros_steps() + ["exec " + " ".join(shlex.quote(word) for word in check)]
        return ["bash", "-c", " && ".join(steps)]

    def argv(self, width: int) -> List[str]:
        """Returns the command that runs the camera node at ``width``."""
        steps = self.ros_steps()
        exposure = [] if self.exposure is None else [
            "-p", "rgb_camera.enable_auto_exposure:=false", "-p", f"rgb_camera.exposure:={self.exposure}"]
        size = []
        for stream in ("color", "depth"):
            size += ["-p", f"{stream}_width:={width}", "-p", f"{stream}_height:={self.height}",
                     "-p", f"{stream}_fps:={self.fps}"]
        # The images keep the driver's default reliable QoS: best-effort loses them (rmem_max is small)
        node = (["ros2", "run", "realsense2_camera", "realsense2_camera_node", "--ros-args",
                 "-r", "__ns:=/camera", "-r", "__node:=camera", "-p", "initial_reset:=true",
                 "-p", "enable_color:=true", "-p", "enable_depth:=true", "-p", "align_depth:=true",
                 "-p", "enable_infra1:=false", "-p", "enable_infra2:=false",
                 "-p", "enable_gyro:=false", "-p", "enable_accel:=false"] + exposure + size +
                ["-r", f"/camera/color/image_raw:=/{self.robot}/rgb",
                 "-r", f"/camera/color/camera_info:=/{self.robot}/camera_info",
                 "-r", f"/camera/aligned_depth_to_color/image_raw:=/{self.robot}/depth"])
        steps.append("exec " + " ".join(shlex.quote(word) for word in node))
        return ["bash", "-c", " && ".join(steps)]

    def request_stop(self, number: int, frame: Any) -> None:
        """
        Signal handler: sends the camera one Ctrl-C, however many stop signals arrive, to its whole process group
        as a terminal does, since ``ros2 run`` starts the node as its own child and only the node stops on it.
        """
        if self.stopping:
            return
        self.stopping = True
        self.report("stopping the camera")
        os.killpg(self.process.pid, signal.SIGINT)

    def watch_check(self) -> None:
        """Reports, once, a brightness check that exited by itself; the camera keeps running."""
        if not self.check_ended and self.check.poll() is not None:
            self.check_ended = True
            self.report(f"the brightness check stopped (exit {self.check.returncode}); the camera keeps running")

    def stop_check(self) -> None:
        """Stops the brightness check if it is still running, killing it if it does not stop in time."""
        if self.check.poll() is not None:
            return
        os.killpg(self.check.pid, signal.SIGTERM)
        try:
            self.check.wait(self.stop_wait)
        except subprocess.TimeoutExpired:
            os.killpg(self.check.pid, signal.SIGKILL)
            self.check.wait()

    def run(self) -> int:
        """
        Runs the camera until stopped or until it exits by itself.

        Returns:
            int: 0 once a stopped camera has exited cleanly; 1 if it had to be killed or exited 0 by itself;
                otherwise its own exit code.
        """
        width = self.width()
        exposure = "auto-exposure" if self.exposure is None else f"exposure {self.exposure}"
        self.report(f"starting the {self.robot} camera: {width}x{self.height} at {self.fps:g} fps, {exposure}")
        # Its own session: a terminal's Ctrl-C would otherwise reach it a second time
        self.process = subprocess.Popen(self.argv(width), env=RosEnvironment.without_conda(), start_new_session=True)
        self.check = subprocess.Popen(self.check_argv(), env=RosEnvironment.without_conda(), start_new_session=True)
        handlers = {number: signal.signal(number, self.request_stop) for number in (signal.SIGTERM, signal.SIGINT)}
        try:
            while self.process.poll() is None and not self.stopping:
                self.watch_check()
                time.sleep(0.05)
            if self.stopping:
                try:
                    self.process.wait(self.stop_wait)
                except subprocess.TimeoutExpired:
                    os.killpg(self.process.pid, signal.SIGKILL)
                    self.process.wait()
                    self.report(f"still running after {self.stop_wait:g} s: killed the camera")
                    return 1
        finally:
            self.stop_check()
            for number, handler in handlers.items():
                signal.signal(number, handler)
        code = self.process.returncode
        if not self.stopping:
            self.report(f"the camera exited by itself (exit {code})")
            return code or 1
        if code not in self.stopped_codes:
            self.report(f"the camera failed while stopping (exit {code})")
            return code
        self.report("camera stopped")
        return 0


def exposure_value(text: str) -> int:
    """
    Parses ``--exposure``: a whole number of 0.1 ms from 1 to 10000, the D455's color exposure range.

    Raises:
        argparse.ArgumentTypeError: For anything else.
    """
    if not text.isdigit() or not 1 <= int(text) <= 10000:
        raise argparse.ArgumentTypeError(f"exposure must be a whole number from 1 to 10000, not {text!r}")
    return int(text)


def main(argv: Optional[List[str]] = None) -> int:
    """
    Runs one robot's camera until stopped; constellation-nexus's ``camera`` job runs it in this checkout.

    Args:
        argv: Command-line arguments; None reads ``sys.argv``.
    Returns:
        int: The launcher's exit code.
    """
    parser = argparse.ArgumentParser(description="Run a RealSense camera for one robot until stopped.")
    parser.add_argument("--robot", required=True, help="the robot's name in its topics, e.g. Go2")
    parser.add_argument("--workspace", type=Path, required=True, help="the colcon workspace this checkout is built in")
    parser.add_argument("--setup", type=Path, action="append", default=[], dest="setups",
                        help="a setup script to source first, e.g. the robot's ROS (repeatable, in order)")
    parser.add_argument("--domain", required=True, help="the ROS domain to publish on")
    parser.add_argument("--dds-config", type=Path, help="a CycloneDDS configuration, relative to this repository")
    parser.add_argument("--exposure", type=exposure_value,
                        help="a fixed color exposure in units of 0.1 ms (1-10000), turning auto-exposure off")
    parser.add_argument("--auto-exposure", action="store_true", help="use auto-exposure, even with --exposure")
    args = parser.parse_args(argv)
    return CameraLauncher(args.robot, args.workspace, args.setups, args.domain, args.dds_config,
                          Path("/sys/bus/usb/devices"), sys.stdout, 30.0, sys.executable,
                          None if args.auto_exposure else args.exposure).run()


if __name__ == "__main__":
    raise SystemExit(main())
