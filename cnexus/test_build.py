from importlib.machinery import SourceFileLoader
from pathlib import Path
from types import ModuleType
from unittest import mock
import importlib.util
import io
import os
import runpy
import subprocess
import sys
import tempfile
import unittest



class BuildTestCase(unittest.TestCase):
    """A fake robot: a workspace, a ROS setup file, librealsense's headers and CMake folder, and a fake colcon."""

    files: Path = Path(__file__).resolve().parent / "test_files"
    packages: tuple = ("realsense2_camera", "realsense2_camera_msgs", "realsense2_description")
    build: ModuleType

    @classmethod
    def setUpClass(cls):
        # cnexus/build has no .py suffix, so it is loaded by path
        loader = SourceFileLoader("cnexus_build", str(Path(__file__).resolve().parent / "build"))
        cls.build = importlib.util.module_from_spec(importlib.util.spec_from_loader(loader.name, loader))
        loader.exec_module(cls.build)

    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.root = Path(self.tmp.name)
        self.workspace = self.root / "realsense_ros2"
        (self.workspace / "src").mkdir(parents=True)
        self.ros_setup = self.root / "foxy/setup.bash"
        self.ros_setup.parent.mkdir()
        self.ros_setup.write_text("export FROM_ROS=foxy\n")
        self.headers = self.root / "include/librealsense2"
        self.headers.mkdir(parents=True)
        (self.headers / "rs.h").write_text("")
        self.lib_root = self.root / "lib"
        (self.lib_root / "aarch64-linux-gnu/cmake/realsense2").mkdir(parents=True)
        self.log = self.root / "colcon.log"
        self.output = io.StringIO()

    def tearDown(self):
        self.tmp.cleanup()

    def builder(self):
        return self.build.WorkspaceBuilder(self.workspace, self.ros_setup, self.headers, self.lib_root, self.output)

    def colcon(self, code: int = 0) -> dict:
        return {"PATH": f"{self.files / 'bin'}:/home/u/miniconda3/envs/cn/bin:/usr/bin:/bin", "CNEXUS_TEST_LOG": str(self.log),
                "CNEXUS_TEST_EXIT": str(code), "CONDA_PREFIX": "/home/u/miniconda3/envs/cn", "ASAN_OPTIONS": "x"}

    def logged(self) -> dict:
        return dict(line.split("=", 1) for line in self.log.read_text().splitlines())


class TestBuild(BuildTestCase):

    def test_colcon_builds_the_workspace_against_the_systems_librealsense(self):
        with mock.patch.dict(os.environ, self.colcon(), clear=True):
            self.assertEqual(0, self.builder().run(clean=False))
        include = self.workspace / "build/cnexus_include"
        self.assertEqual({"cwd": str(self.workspace), "from_ros": "foxy", "conda": "", "asan": "",
                          "args": "build --cmake-args -DCMAKE_BUILD_TYPE=Release "
                                  f"-Drealsense2_DIR={self.lib_root}/aarch64-linux-gnu/cmake/realsense2 "
                                  f"-DPYTHON_EXECUTABLE=/usr/bin/python3 -DCMAKE_CXX_FLAGS=-I{include}"},
                         self.logged())
        # The system's headers come first, ahead of the older ones ROS ships
        self.assertEqual(self.headers, (include / "librealsense2").resolve())

    def test_a_failed_build_returns_colcons_exit_code(self):
        with mock.patch.dict(os.environ, self.colcon(2), clear=True):
            self.assertEqual(2, self.builder().run(clean=False))

    def test_a_wrong_header_link_is_replaced_and_a_right_one_kept(self):
        include = self.workspace / "build/cnexus_include"
        include.mkdir(parents=True)
        (include / "librealsense2").symlink_to(self.root)
        with mock.patch.dict(os.environ, self.colcon(), clear=True):
            self.builder().run(clean=False)
            self.assertEqual(self.headers, (include / "librealsense2").resolve())
            self.builder().run(clean=False)
        self.assertEqual(self.headers, (include / "librealsense2").resolve())

    def test_clean_removes_only_this_repositorys_packages(self):
        for folder in ("build", "install"):
            for package in self.packages + ("other_package",):
                (self.workspace / folder / package).mkdir(parents=True)
                (self.workspace / folder / package / "file").write_text("")
        (self.workspace / "install/setup.bash").write_text("")
        with mock.patch.dict(os.environ, self.colcon(), clear=True):
            self.assertEqual(0, self.builder().run(clean=True))
        self.assertEqual(["cnexus_include", "other_package"], sorted(p.name for p in (self.workspace / "build").iterdir()))
        self.assertEqual(["other_package", "setup.bash"], sorted(p.name for p in (self.workspace / "install").iterdir()))
        self.assertIn("removed", self.output.getvalue())

    def test_clean_with_nothing_built_yet(self):
        with mock.patch.dict(os.environ, self.colcon(), clear=True):
            self.assertEqual(0, self.builder().run(clean=True))


class TestRefusals(BuildTestCase):

    def run_refused(self) -> str:
        with mock.patch.dict(os.environ, self.colcon(), clear=True):
            self.assertEqual(1, self.builder().run(clean=False))
        self.assertFalse(self.log.exists())
        return self.output.getvalue()

    def test_no_librealsense_headers(self):
        (self.headers / "rs.h").unlink()
        self.assertIn(f"no librealsense headers at {self.headers}", self.run_refused())

    def test_no_or_several_cmake_folders(self):
        (self.lib_root / "aarch64-linux-gnu/cmake/realsense2").rmdir()
        self.assertIn(f"no librealsense CMake folder under {self.lib_root}", self.run_refused())
        (self.lib_root / "aarch64-linux-gnu/cmake/realsense2").mkdir()
        (self.lib_root / "x86_64-linux-gnu/cmake/realsense2").mkdir(parents=True)
        self.output = io.StringIO()
        self.assertIn("2 librealsense CMake folders", self.run_refused())

    def test_no_ros_setup(self):
        self.ros_setup.unlink()
        self.assertIn(f"no ROS setup at {self.ros_setup}", self.run_refused())


class TestMain(BuildTestCase):

    def test_the_workspace_is_two_folders_above_the_checkout(self):
        with mock.patch.object(self.build, "WorkspaceBuilder") as builder:
            builder.return_value.run.return_value = 3
            self.assertEqual(3, self.build.main(["--clean", "27f72f8", "9c9ea5b"]))
        repo = Path(self.build.__file__).resolve().parents[1]
        builder.assert_called_once_with(repo.parents[1], Path("/opt/ros/foxy/setup.bash"))
        builder.return_value.run.assert_called_once_with(clean=True)
        with mock.patch.object(self.build, "WorkspaceBuilder") as builder:
            self.build.main(["27f72f8", "9c9ea5b", "--ros-setup", "/opt/ros/humble/setup.bash"])
        builder.assert_called_once_with(repo.parents[1], Path("/opt/ros/humble/setup.bash"))
        builder.return_value.run.assert_called_once_with(clean=False)

    def test_commits_are_required(self):
        with mock.patch("sys.stderr", io.StringIO()), self.assertRaises(SystemExit):
            self.build.main(["27f72f8"])

    def test_runs_as_an_executable_with_the_robots_python(self):
        script = Path(self.build.__file__)
        self.assertTrue(os.access(script, os.X_OK))
        self.assertEqual("#!/usr/bin/python3", script.read_text().splitlines()[0])
        completed = subprocess.run([sys.executable, str(script), "--help"], capture_output=True, text=True)
        self.assertEqual(0, completed.returncode)
        self.assertIn("--clean", completed.stdout)
        # And its exit code is main's
        with mock.patch.object(sys, "argv", [str(script), "27f72f8", "9c9ea5b", "--ros-setup", str(self.root / "none")]), \
                mock.patch("sys.stdout", io.StringIO()) as printed, self.assertRaises(SystemExit) as exited:
            runpy.run_path(str(script), run_name="__main__")
        self.assertEqual(1, exited.exception.code)
        self.assertIn("no ROS setup at", printed.getvalue())


if __name__ == "__main__":
    unittest.main()
