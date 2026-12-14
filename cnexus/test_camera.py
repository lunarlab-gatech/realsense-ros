from camera import CameraLauncher, main
from pathlib import Path
from typing import Dict, List, Optional
from unittest import mock
import io
import os
import runpy
import signal
import subprocess
import sys
import tempfile
import threading
import unittest


class CameraTestCase(unittest.TestCase):
    """A fake USB device tree and workspace, and a launcher for the Go2's settings."""

    files: Path = Path(__file__).resolve().parent / "test_files"
    repo: Path = Path(__file__).resolve().parents[1]

    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.root = Path(self.tmp.name)
        self.usb = self.root / "usb"
        self.usb.mkdir()
        self.workspace = self.root / "realsense_ros2"
        (self.workspace / "install").mkdir(parents=True)
        (self.workspace / "install/setup.bash").write_text("")
        self.foxy = self.root / "foxy.bash"
        self.foxy.write_text("export FROM_FOXY=1\n")
        self.output = io.StringIO()

    def tearDown(self):
        self.tmp.cleanup()

    def device(self, name: str, vendor: Optional[str], speed: Optional[str]) -> None:
        device = self.usb / name
        device.mkdir()
        if vendor is not None:
            (device / "idVendor").write_text(vendor + "\n")
        if speed is not None:
            (device / "speed").write_text(speed + "\n")

    def launcher(self, robot: str = "Go2", dds_config: Optional[Path] = None, stop_wait: float = 5.0,
                 exposure: Optional[int] = None) -> CameraLauncher:
        return CameraLauncher(robot, self.workspace, [self.foxy], "0", dds_config, self.usb, self.output, stop_wait,
                              str(self.files / "bin/check_python"), exposure)


class TestWidth(CameraTestCase):

    def test_usb_3_streams_848_wide(self):
        self.device("1-1", "8086", "5000")
        self.device("1-2", "0bda", "480")  # another vendor's slow device does not count
        self.assertEqual(848, self.launcher().width())
        self.assertEqual("", self.output.getvalue())

    def test_usb_2_streams_640_wide(self):
        self.device("2-1", "8086", "480")
        self.assertEqual(640, self.launcher().width())
        self.assertEqual("RealSense on USB 2.0 (480 Mb/s): streaming 640x480\n", self.output.getvalue())

    def test_devices_without_a_vendor_or_speed_and_no_camera(self):
        self.device("usb1", None, "5000")
        self.device("1-0:1.0", "8086", None)
        self.device("1-3", "8086", "not a number")
        self.assertEqual(848, self.launcher().width())


class TestCommand(CameraTestCase):

    def test_the_go2s_camera(self):
        self.device("2-1", "8086", "5000")
        argv = self.launcher(dds_config=Path("cnexus/dds/go2_body_link_cyclonedds.xml")).argv(848)
        self.assertEqual(["bash", "-c"], argv[:2])
        self.assertEqual(
            f"source {self.foxy} && source {self.workspace}/install/setup.bash && "
            f"export ROS_DOMAIN_ID=0 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp "
            f"CYCLONEDDS_URI=file://{self.repo}/cnexus/dds/go2_body_link_cyclonedds.xml && "
            "exec ros2 run realsense2_camera realsense2_camera_node --ros-args "
            "-r __ns:=/camera -r __node:=camera -p initial_reset:=true "
            "-p enable_color:=true -p enable_depth:=true -p align_depth:=true "
            "-p enable_infra1:=false -p enable_infra2:=false -p enable_gyro:=false -p enable_accel:=false "
            "-p color_width:=848 -p color_height:=480 -p color_fps:=15.0 "
            "-p depth_width:=848 -p depth_height:=480 -p depth_fps:=15.0 "
            "-r /camera/color/image_raw:=/Go2/rgb -r /camera/color/camera_info:=/Go2/camera_info "
            "-r /camera/aligned_depth_to_color/image_raw:=/Go2/depth", argv[2])

    def test_without_a_dds_config_and_with_quoting(self):
        launcher = CameraLauncher("Robot 1", Path("/w s"), [Path("/a b.bash")], "73", None, self.usb, self.output, 5.0,
                                  "/usr/bin/python3", None)
        script = launcher.argv(640)[2]
        self.assertTrue(script.startswith("source '/a b.bash' && source '/w s/install/setup.bash' && "
                                          "export ROS_DOMAIN_ID=73 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp && exec "))
        self.assertIn("-p color_width:=640 -p color_height:=480", script)
        self.assertIn("-p depth_width:=640 -p depth_height:=480", script)
        self.assertTrue(script.endswith("-r '/camera/color/image_raw:=/Robot 1/rgb' "
                                        "-r '/camera/color/camera_info:=/Robot 1/camera_info' "
                                        "-r '/camera/aligned_depth_to_color/image_raw:=/Robot 1/depth'"))

    def test_a_fixed_exposure_turns_auto_exposure_off(self):
        script = self.launcher(exposure=80).argv(848)[2]
        self.assertIn("-p enable_gyro:=false -p enable_accel:=false "
                      "-p rgb_camera.enable_auto_exposure:=false -p rgb_camera.exposure:=80 "
                      "-p color_width:=848 ", script)

    def test_auto_exposure_sets_no_exposure(self):
        self.assertNotIn("rgb_camera", self.launcher(exposure=None).argv(848)[2])

    def test_the_go2s_brightness_check(self):
        argv = self.launcher(dds_config=Path("cnexus/dds/go2_body_link_cyclonedds.xml")).check_argv()
        self.assertEqual(["bash", "-c"], argv[:2])
        self.assertEqual(
            f"source {self.foxy} && source {self.workspace}/install/setup.bash && "
            f"export ROS_DOMAIN_ID=0 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp "
            f"CYCLONEDDS_URI=file://{self.repo}/cnexus/dds/go2_body_link_cyclonedds.xml && "
            f"exec {self.files}/bin/check_python {self.repo}/cnexus/brightness.py --topic /Go2/rgb", argv[2])

    def test_the_brightness_check_quoted(self):
        launcher = CameraLauncher("Robot 1", Path("/w s"), [Path("/a b.bash")], "73", None, self.usb, self.output, 5.0,
                                  "/opt/my python/bin/python3", None)
        self.assertTrue(launcher.check_argv()[2].endswith(
            f"exec '/opt/my python/bin/python3' {self.repo}/cnexus/brightness.py --topic '/Robot 1/rgb'"))


class TestRun(CameraTestCase):
    """Runs the launcher with a fake ros2, stopped by SIGTERM as systemd stops a job."""

    def run_camera(self, env: Dict[str, str], terms: List[float] = (), stop_wait: float = 5.0,
                   exposure: Optional[int] = None) -> int:
        self.log = self.root / "commands.log"
        self.log.touch()
        self.check_log = self.root / "check.log"
        self.check_log.touch()
        launcher = self.launcher(stop_wait=stop_wait, exposure=exposure)
        timers = [threading.Timer(delay, os.kill, (os.getpid(), signal.SIGTERM)) for delay in terms]
        with mock.patch.dict(os.environ, {"PATH": f"{self.files / 'bin'}:/usr/bin:/bin",
                                          "CNEXUS_TEST_LOG": str(self.log), "CNEXUS_TEST_PYTHON": sys.executable,
                                          "CNEXUS_TEST_CHECK_LOG": str(self.check_log),
                                          **env}):
            for timer in timers:
                timer.start()
            try:
                return launcher.run()
            finally:
                for timer in timers:
                    timer.cancel()

    def logged(self) -> List[str]:
        return self.log.read_text().splitlines()

    def check_logged(self) -> List[str]:
        return self.check_log.read_text().splitlines()

    def check_is_gone(self) -> None:
        check = int(next(line for line in self.check_logged() if line.startswith("check=")).split("=")[1])
        with self.assertRaises(ProcessLookupError):
            os.kill(check, 0)

    def test_a_stop_reaches_the_camera_once_and_it_closes(self):
        before = (signal.getsignal(signal.SIGTERM), signal.getsignal(signal.SIGINT))
        # The second SIGTERM arrives while it is still stopping, and must not interrupt it again
        self.assertEqual(0, self.run_camera({"CNEXUS_TEST_SHOW": "FROM_FOXY,ROS_DOMAIN_ID,CONDA_PREFIX",
                                             "CNEXUS_TEST_STOP_S": "0.6", "CNEXUS_TEST_EXIT": "0",
                                             "CONDA_PREFIX": "/home/u/miniconda3/envs/cn"}, terms=[1.0, 1.2]))
        logged = self.logged()
        self.assertTrue(logged[0].startswith("ros2 run realsense2_camera realsense2_camera_node --ros-args "))
        # The camera runs without conda
        self.assertEqual(["FROM_FOXY=1", "ROS_DOMAIN_ID=0", "CONDA_PREFIX=<unset>"], logged[1:4])
        # Its own process group: a terminal's Ctrl-C must not reach it a second time
        self.assertNotEqual(f"group={os.getpgrp()}", logged[4])
        self.assertEqual(["starting the Go2 camera: 848x480 at 15 fps, auto-exposure", "stopping the camera",
                          "camera stopped"], self.output.getvalue().splitlines())
        self.assertEqual(before, (signal.getsignal(signal.SIGTERM), signal.getsignal(signal.SIGINT)))
        # The brightness check ran beside it, with the robot's ROS, in a process group of its own, and stopped too
        checked = self.check_logged()
        self.assertEqual([f"check {self.repo}/cnexus/brightness.py --topic /Go2/rgb", "FROM_FOXY=1"], checked[:2])
        self.assertNotEqual(f"group={os.getpgrp()}", checked[2])
        self.check_is_gone()

    def test_the_brightness_check_starts_after_the_camera(self):
        started: List[str] = []
        real_popen = subprocess.Popen

        def popen(argv: List[str], **kwargs) -> subprocess.Popen:
            started.append("camera" if "ros2 run" in argv[2] else "check" if "brightness.py" in argv[2] else argv[2])
            return real_popen(argv, **kwargs)

        with mock.patch("subprocess.Popen", side_effect=popen):
            self.assertEqual(0, self.run_camera({}, terms=[0.5]))
        self.assertEqual(["camera", "check"], started)

    def test_a_failing_brightness_check_leaves_the_camera_running(self):
        self.assertEqual(0, self.run_camera({"CNEXUS_TEST_CHECK_EARLY": "1"}, terms=[1.0]))
        self.assertEqual(["starting the Go2 camera: 848x480 at 15 fps, auto-exposure",
                          "the brightness check stopped (exit 1); the camera keeps running",
                          "stopping the camera", "camera stopped"], self.output.getvalue().splitlines())

    def test_a_brightness_check_that_will_not_stop_is_killed(self):
        self.assertEqual(0, self.run_camera({"CNEXUS_TEST_CHECK_STUCK": "1"}, terms=[0.5], stop_wait=0.5))
        self.check_is_gone()

    def test_a_camera_that_exits_by_itself_stops_the_brightness_check(self):
        self.assertEqual(4, self.run_camera({"CNEXUS_TEST_EARLY": "4", "CNEXUS_TEST_CHECK_STUCK": "1"}))
        self.check_is_gone()

    def test_the_report_names_a_fixed_exposure(self):
        self.assertEqual(0, self.run_camera({}, terms=[0.5], exposure=80))
        self.assertEqual("starting the Go2 camera: 848x480 at 15 fps, exposure 80", self.output.getvalue().splitlines()[0])

    def test_ros2s_answer_to_the_interrupt_is_a_clean_stop(self):
        self.assertEqual(0, self.run_camera({"CNEXUS_TEST_EXIT": "2"}, terms=[0.5]))

    def test_a_camera_that_fails_while_stopping(self):
        self.assertEqual(3, self.run_camera({"CNEXUS_TEST_EXIT": "3"}, terms=[0.5]))
        self.assertEqual("the camera failed while stopping (exit 3)", self.output.getvalue().splitlines()[-1])

    def test_a_camera_that_will_not_stop_is_killed(self):
        self.assertEqual(1, self.run_camera({"CNEXUS_TEST_STUCK": "1"}, terms=[0.5], stop_wait=0.5))
        self.assertEqual("still running after 0.5 s: killed the camera", self.output.getvalue().splitlines()[-1])
        # The node itself is killed too, not only ros2 run, which started it
        node = int(next(line for line in self.logged() if line.startswith("node=")).split("=")[1])
        with self.assertRaises(ProcessLookupError):
            os.kill(node, 0)

    def test_a_camera_that_exits_by_itself(self):
        self.assertEqual(4, self.run_camera({"CNEXUS_TEST_EARLY": "4"}))
        self.assertEqual("the camera exited by itself (exit 4)", self.output.getvalue().splitlines()[-1])
        # Exiting 0 without being stopped still fails the job
        self.assertEqual(1, self.run_camera({"CNEXUS_TEST_EARLY": "0"}))


class TestMain(CameraTestCase):

    def test_options_reach_the_launcher(self):
        with mock.patch.object(CameraLauncher, "run", autospec=True, return_value=5) as run:
            code = main(["--robot", "Go2", "--workspace", str(self.workspace), "--setup", "/opt/ros/foxy/setup.bash",
                         "--setup", "/c/setup.bash", "--domain", "0",
                         "--dds-config", "cnexus/dds/go2_body_link_cyclonedds.xml"])
        launcher = run.call_args.args[0]
        self.assertEqual(5, code)
        self.assertEqual(("Go2", self.workspace, [Path("/opt/ros/foxy/setup.bash"), Path("/c/setup.bash")], "0",
                          Path("cnexus/dds/go2_body_link_cyclonedds.xml"), Path("/sys/bus/usb/devices"), 30.0,
                          sys.executable, None),
                         (launcher.robot, launcher.workspace, launcher.setups, launcher.domain, launcher.dds_config,
                          launcher.usb_devices, launcher.stop_wait, launcher.python, launcher.exposure))

    def test_defaults(self):
        with mock.patch.object(CameraLauncher, "run", autospec=True, return_value=0) as run:
            main(["--robot", "Go2", "--workspace", "/w", "--domain", "0"])
        launcher = run.call_args.args[0]
        self.assertEqual(([], None), (launcher.setups, launcher.dds_config))

    def exposure_of(self, options: List[str]) -> Optional[int]:
        with mock.patch.object(CameraLauncher, "run", autospec=True, return_value=0) as run:
            main(["--robot", "Go2", "--workspace", "/w", "--domain", "0"] + options)
        return run.call_args.args[0].exposure

    def test_a_fixed_exposure(self):
        self.assertEqual(80, self.exposure_of(["--exposure", "80"]))
        self.assertEqual(1, self.exposure_of(["--exposure", "1"]))
        self.assertEqual(10000, self.exposure_of(["--exposure", "10000"]))

    def test_auto_exposure_wins_over_a_fixed_exposure(self):
        self.assertIsNone(self.exposure_of(["--exposure", "80", "--auto-exposure"]))
        self.assertIsNone(self.exposure_of(["--auto-exposure"]))

    def test_exposures_out_of_range_are_refused(self):
        for value in ("0", "10001", "eighty", "-5"):
            with self.subTest(value=value), mock.patch("sys.stderr", io.StringIO()) as err, \
                    self.assertRaises(SystemExit) as exit_context:
                main(["--robot", "Go2", "--workspace", "/w", "--domain", "0", "--exposure", value])
            self.assertEqual(2, exit_context.exception.code)
            self.assertIn("exposure must be a whole number from 1 to 10000", err.getvalue())

    def test_runs_as_a_script(self):
        with mock.patch("sys.argv", ["camera.py", "--help"]), mock.patch("sys.stdout", io.StringIO()) as out, \
                self.assertRaises(SystemExit) as exit_context:
            runpy.run_path(str(Path(__file__).resolve().parent / "camera.py"), run_name="__main__")
        self.assertEqual(0, exit_context.exception.code)
        self.assertIn("Run a RealSense camera for one robot until stopped.", out.getvalue())

    def test_the_repositorys_dds_config_exists(self):
        self.assertTrue((self.repo / "cnexus/dds/go2_body_link_cyclonedds.xml").is_file())


if __name__ == "__main__":
    unittest.main()
