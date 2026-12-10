from ros_environment import RosEnvironment
from unittest import mock
import os
import unittest


class TestRosEnvironment(unittest.TestCase):

    def test_conda_and_asan_options_are_left_out(self):
        with mock.patch.dict(os.environ, {"PATH": "/home/u/miniconda3/envs/cn/bin:/opt/miniforge3/bin:/usr/bin:/bin",
                                          "CONDA_PREFIX": "/home/u/miniconda3/envs/cn", "CONDA_DEFAULT_ENV": "cn",
                                          "ASAN_OPTIONS": "x" * 10, "HOME": "/home/u"}, clear=True):
            self.assertEqual({"PATH": "/usr/bin:/bin", "HOME": "/home/u"}, RosEnvironment.without_conda())

    def test_no_path_at_all(self):
        with mock.patch.dict(os.environ, {"HOME": "/home/u"}, clear=True):
            self.assertEqual({"PATH": "", "HOME": "/home/u"}, RosEnvironment.without_conda())


if __name__ == "__main__":
    unittest.main()
