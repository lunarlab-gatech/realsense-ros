from pathlib import Path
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
    480-line color mode, or 640x480 on a USB 2.0 link, which cannot carry that. Uses only the standard library
    and Python 3.8, as it runs on the robot's system Python.

    Attributes:
        robot: The robot's name in its topics, e.g. ``"Go2"``.
        workspace: The colcon workspace this checkout is built in, whose ``install/setup.bash`` is sourced last.
        setups: Setup scripts sourced first, in order, e.g. the robot's ROS distribution.
        domain: The ROS domain it publishes on.
        dds_config: A CycloneDDS configuration in this repository, relative to it; None for DDS's defaults.
        usb_devices: Where the kernel lists USB devices, to read the camera's link speed.
        output: Where the launcher reports.
        stop_wait: Seconds the camera gets to stop before it is killed.
        stopping: Whether a stop was asked for.
        process: The running camera; None before it starts.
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
    stopping: bool
    process: Optional[subprocess.Popen]

    def __init__(self, robot: str, workspace: Path, setups: List[Path], domain: str, dds_config: Optional[Path],
                 usb_devices: Path, output: TextIO, stop_wait: float):
        self.robot = robot
        self.workspace = workspace
        self.setups = setups
        self.domain = domain
        self.dds_config = dds_config
        self.usb_devices = usb_devices
        self.output = output
        self.stop_wait = stop_wait
        self.stopping = False
        self.process = None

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

    def argv(self, width: int) -> List[str]:
        """Returns the command that runs the camera node at ``width``."""
        steps = [f"source {shlex.quote(str(setup))}" for setup in self.setups]
        steps.append(f"source {shlex.quote(str(self.workspace / 'install/setup.bash'))}")
        exports = [f"ROS_DOMAIN_ID={shlex.quote(self.domain)}", "RMW_IMPLEMENTATION=rmw_cyclonedds_cpp"]
        if self.dds_config is not None:
            repo = Path(__file__).resolve().parents[1]
            exports.append(f"CYCLONEDDS_URI=file://{shlex.quote(str(repo / self.dds_config))}")
        steps.append("export " + " ".join(exports))
        size = []
        for stream in ("color", "depth"):
            size += ["-p", f"{stream}_width:={width}", "-p", f"{stream}_height:={self.height}",
                     "-p", f"{stream}_fps:={self.fps}"]
        # The images keep the driver's default reliable QoS: best-effort loses them (rmem_max is small)
        node = (["ros2", "run", "realsense2_camera", "realsense2_camera_node", "--ros-args",
                 "-r", "__ns:=/camera", "-r", "__node:=camera", "-p", "initial_reset:=true",
                 "-p", "enable_color:=true", "-p", "enable_depth:=true", "-p", "align_depth:=true",
                 "-p", "enable_infra1:=false", "-p", "enable_infra2:=false",
                 "-p", "enable_gyro:=false", "-p", "enable_accel:=false"] + size +
                ["-r", f"/camera/color/image_raw:=/{self.robot}/rgb",
                 "-r", f"/camera/color/camera_info:=/{self.robot}/camera_info",
                 "-r", f"/camera/aligned_depth_to_color/image_raw:=/{self.robot}/depth"])
        steps.append("exec " + " ".join(shlex.quote(word) for word in node))
        return ["bash", "-c", " && ".join(steps)]

    def environment(self) -> Dict[str, str]:
        """
        Returns the camera's environment: this one without conda, whose Python would shadow the robot's ROS, and
        without ASAN_OPTIONS, which Foxy's maliput hooks grow on every source past the environment's size limit.
        """
        environment = {name: value for name, value in os.environ.items()
                       if not name.startswith("CONDA_") and name != "ASAN_OPTIONS"}
        environment["PATH"] = ":".join(path for path in environment.get("PATH", "").split(":")
                                       if "conda" not in path and "miniforge" not in path)
        return environment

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

    def run(self) -> int:
        """
        Runs the camera until stopped or until it exits by itself.

        Returns:
            int: 0 once a stopped camera has exited cleanly; 1 if it had to be killed or exited 0 by itself;
                otherwise its own exit code.
        """
        width = self.width()
        self.report(f"starting the {self.robot} camera: {width}x{self.height} at {self.fps:g} fps")
        # Its own session: a terminal's Ctrl-C would otherwise reach it a second time
        self.process = subprocess.Popen(self.argv(width), env=self.environment(), start_new_session=True)
        handlers = {number: signal.signal(number, self.request_stop) for number in (signal.SIGTERM, signal.SIGINT)}
        try:
            while self.process.poll() is None and not self.stopping:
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
    args = parser.parse_args(argv)
    return CameraLauncher(args.robot, args.workspace, args.setups, args.domain, args.dds_config,
                          Path("/sys/bus/usb/devices"), sys.stdout, 30.0).run()


if __name__ == "__main__":
    raise SystemExit(main())
