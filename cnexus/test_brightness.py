from brightness import BrightnessWatch, FrameTaker, main
from pathlib import Path
from types import ModuleType, SimpleNamespace
from typing import Any, List, Optional
from unittest import mock
import array
import io
import runpy
import sys
import time
import unittest


class Stop(Exception):
    """Ends a watch's endless loop in a test."""


class Frame:
    """A colour image as ``sensor_msgs/Image`` carries it: rows of ``step`` bytes, 3 per pixel."""

    width: int
    height: int
    step: int
    data: bytes

    def __init__(self, width: int, height: int, pixels: List[List[tuple]], padding: int = 0):
        self.width = width
        self.height = height
        self.step = width * 3 + padding
        self.data = b"".join(bytes(value for pixel in row for value in pixel) + bytes(padding) for row in pixels)


def filled(width: int, height: int, pixel: tuple) -> Frame:
    return Frame(width, height, [[pixel] * width for _ in range(height)])


class TestBlownOutShare(unittest.TestCase):

    def setUp(self):
        self.watch = BrightnessWatch(io.StringIO())

    def test_all_white_and_all_dark(self):
        self.assertEqual(1.0, self.watch.blown_out_share(filled(16, 8, (255, 255, 255))))
        self.assertEqual(0.0, self.watch.blown_out_share(filled(16, 8, (120, 130, 140))))

    def test_a_pixel_is_blown_out_only_when_all_three_colours_are(self):
        self.assertEqual(1.0, self.watch.blown_out_share(filled(4, 4, (250, 250, 250))))
        self.assertEqual(0.0, self.watch.blown_out_share(filled(4, 4, (249, 255, 255))))
        self.assertEqual(0.0, self.watch.blown_out_share(filled(4, 4, (255, 249, 255))))
        self.assertEqual(0.0, self.watch.blown_out_share(filled(4, 4, (255, 255, 249))))

    def test_only_every_4th_pixel_of_every_4th_row_is_looked_at(self):
        # 8x8: the 4 looked-at pixels are (0,0), (4,0), (0,4), (4,4)
        looked_at_white = [[(255, 255, 255) if x % 4 == 0 and y % 4 == 0 else (0, 0, 0) for x in range(8)]
                           for y in range(8)]
        self.assertEqual(1.0, self.watch.blown_out_share(Frame(8, 8, looked_at_white)))
        others_white = [[(0, 0, 0) if x % 4 == 0 and y % 4 == 0 else (255, 255, 255) for x in range(8)]
                        for y in range(8)]
        self.assertEqual(0.0, self.watch.blown_out_share(Frame(8, 8, others_white)))
        one_looked_at = [[(255, 255, 255) if (x, y) == (4, 4) else (0, 0, 0) for x in range(8)] for y in range(8)]
        self.assertEqual(0.25, self.watch.blown_out_share(Frame(8, 8, one_looked_at)))

    def test_row_padding_is_skipped(self):
        # Each row ends with 6 padding bytes of 255, which are not pixels
        self.assertEqual(0.0, self.watch.blown_out_share(Frame(4, 4, [[(0, 0, 0)] * 4] * 4, padding=6)))

    def test_an_array_of_bytes_as_rclpy_gives_it(self):
        frame = filled(4, 4, (255, 255, 255))
        frame.data = array.array("B", frame.data)
        self.assertEqual(1.0, self.watch.blown_out_share(frame))


class TestJudge(unittest.TestCase):

    def setUp(self):
        self.output = io.StringIO()
        self.watch = BrightnessWatch(self.output)

    def share_frame(self, blown: int) -> Frame:
        """A 40x40 frame whose 100 looked-at pixels include ``blown`` white ones."""
        looked_at = [(x, y) for y in range(0, 40, 4) for x in range(0, 40, 4)][:blown]
        white = set(looked_at)
        return Frame(40, 40, [[(255, 255, 255) if (x, y) in white else (10, 10, 10) for x in range(40)]
                              for y in range(40)])

    def lines(self) -> List[str]:
        return self.output.getvalue().splitlines()

    def test_half_blown_out_is_ok_and_one_pixel_more_is_overexposed(self):
        self.watch.judge(self.share_frame(50), 10.0)
        self.watch.judge(self.share_frame(51), 10.0)
        self.assertEqual(["colour OK (50% blown out)",
                          "WARNING: colour frames are overexposed (51% blown out); restart the camera job"],
                         self.lines())

    def test_ok_then_overexposed_then_back_to_normal(self):
        for blown in (7, 98, 9):
            self.watch.judge(self.share_frame(blown), 10.0)
        self.assertEqual(["colour OK (7% blown out)",
                          "WARNING: colour frames are overexposed (98% blown out); restart the camera job",
                          "colour back to normal (9% blown out)"], self.lines())

    def test_only_changes_are_printed(self):
        for blown in (7, 8, 98, 99, 100, 9, 10):
            self.watch.judge(self.share_frame(blown), 10.0)
        self.assertEqual(3, len(self.lines()))

    def test_overexposed_from_the_first_frame(self):
        self.watch.judge(self.share_frame(100), 30.0)
        self.assertEqual(["WARNING: colour frames are overexposed (100% blown out); restart the camera job"],
                         self.lines())

    def test_a_missed_frame_then_frames_again(self):
        self.watch.judge(self.share_frame(7), 30.0)
        self.watch.judge(None, 10.0)
        self.watch.judge(None, 10.0)
        self.watch.judge(self.share_frame(7), 10.0)
        self.watch.judge(None, 10.0)
        self.watch.judge(self.share_frame(100), 10.0)
        self.assertEqual(["colour OK (7% blown out)", "WARNING: no colour frame in 10 s",
                          "colour back to normal (7% blown out)", "WARNING: no colour frame in 10 s",
                          "WARNING: colour frames are overexposed (100% blown out); restart the camera job"],
                         self.lines())

    def test_no_frame_at_start(self):
        self.watch.judge(None, 30.0)
        self.assertEqual(["WARNING: no colour frame in 30 s"], self.lines())


class FakeTaker:
    """Hands out frames in turn, recording how long it was asked to wait for each."""

    frames: List[Optional[Frame]]
    waits: List[float]

    def __init__(self, frames: List[Optional[Frame]]):
        self.frames = frames
        self.waits = []

    def take(self, wait: float) -> Optional[Frame]:
        self.waits.append(wait)
        return self.frames.pop(0)


class TestRun(unittest.TestCase):

    def test_checks_every_10_s_waiting_30_s_for_the_first_frame(self):
        output = io.StringIO()
        taker = FakeTaker([filled(8, 8, (10, 10, 10)), filled(8, 8, (255, 255, 255)), None])
        sleeps: List[float] = []

        def sleep(seconds: float) -> None:
            sleeps.append(seconds)
            if len(sleeps) == 3:
                raise Stop()

        with self.assertRaises(Stop):
            BrightnessWatch(output).run(taker, sleep)
        self.assertEqual([30.0, 10.0, 10.0], taker.waits)
        self.assertEqual([10.0, 10.0, 10.0], sleeps)
        self.assertEqual(["colour OK (0% blown out)",
                          "WARNING: colour frames are overexposed (100% blown out); restart the camera job",
                          "WARNING: no colour frame in 10 s"], output.getvalue().splitlines())


class FakeNode:
    """A node whose subscriptions are recorded, and whose callbacks spin_once delivers."""

    def __init__(self, deliver_on_spin: Optional[int]):
        self.deliver_on_spin = deliver_on_spin
        self.subscriptions: List[tuple] = []
        self.destroyed: List[Any] = []
        self.spins = 0
        self.live: Optional[tuple] = None

    def create_subscription(self, kind: Any, topic: str, callback: Any, depth: int) -> str:
        handle = f"subscription {len(self.subscriptions)}"
        self.subscriptions.append((kind, topic, depth))
        self.live = (handle, callback)
        return handle

    def destroy_subscription(self, handle: str) -> None:
        self.destroyed.append(handle)
        self.live = None


class TestFrameTaker(unittest.TestCase):

    def setUp(self):
        self.tenths = 1000  # whole tenths of a second, so waits add up exactly
        self.spun: List[tuple] = []

    def clock(self) -> float:
        return self.tenths / 10

    def spin_once(self, node: FakeNode, timeout_sec: float) -> None:
        self.spun.append((node, timeout_sec))
        node.spins += 1
        self.tenths += round(timeout_sec * 10)
        if node.spins == node.deliver_on_spin and node.live is not None:
            node.live[1]("the frame")

    def test_takes_one_frame_then_unsubscribes(self):
        node = FakeNode(deliver_on_spin=3)
        taker = FrameTaker(node, "Image", "/Go2/rgb", self.spin_once, self.clock)
        self.assertEqual("the frame", taker.take(10.0))
        self.assertEqual([("Image", "/Go2/rgb", 1)], node.subscriptions)
        self.assertEqual(["subscription 0"], node.destroyed)
        self.assertEqual([(node, 0.1)] * 3, self.spun)

    def test_gives_up_after_the_wait_and_still_unsubscribes(self):
        node = FakeNode(deliver_on_spin=None)
        taker = FrameTaker(node, "Image", "/Go2/rgb", self.spin_once, self.clock)
        self.assertIsNone(taker.take(1.0))
        self.assertEqual(["subscription 0"], node.destroyed)
        self.assertEqual(10, node.spins)

    def test_unsubscribes_when_spinning_fails(self):
        node = FakeNode(deliver_on_spin=None)

        def failing_spin(spun_node: FakeNode, timeout_sec: float) -> None:
            raise RuntimeError("context shut down")

        with self.assertRaises(RuntimeError):
            FrameTaker(node, "Image", "/Go2/rgb", failing_spin, self.clock).take(10.0)
        self.assertEqual(["subscription 0"], node.destroyed)

    def test_subscribes_afresh_for_each_frame(self):
        node = FakeNode(deliver_on_spin=1)
        taker = FrameTaker(node, "Image", "/Go2/rgb", self.spin_once, self.clock)
        taker.take(10.0)
        node.spins = 0
        taker.take(10.0)
        self.assertEqual(["subscription 0", "subscription 1"], node.destroyed)


class FakeRos:
    """Stands in for rclpy and sensor_msgs.msg in sys.modules."""

    def __init__(self, ok: bool):
        self.calls: List[str] = []
        self.node = SimpleNamespace(destroy_node=self.destroy_node)
        self.rclpy = ModuleType("rclpy")
        self.rclpy.init = self.init
        self.rclpy.create_node = self.create_node
        self.rclpy.spin_once = "rclpy.spin_once"
        self.rclpy.ok = mock.Mock(return_value=ok)
        self.rclpy.shutdown = self.shutdown
        self.sensor_msgs = ModuleType("sensor_msgs")
        self.msg = ModuleType("sensor_msgs.msg")
        self.msg.Image = "sensor_msgs.msg.Image"
        self.sensor_msgs.msg = self.msg

    def init(self) -> None:
        self.calls.append("init")

    def create_node(self, name: str) -> SimpleNamespace:
        self.calls.append(f"node {name}")
        return self.node

    def destroy_node(self) -> None:
        self.calls.append("destroy node")

    def shutdown(self) -> None:
        self.calls.append("shutdown")

    def modules(self) -> dict:
        return {"rclpy": self.rclpy, "sensor_msgs": self.sensor_msgs, "sensor_msgs.msg": self.msg}


class TestMain(unittest.TestCase):

    def run_main(self, ros: FakeRos, ending: Optional[BaseException]) -> tuple:
        with mock.patch.dict(sys.modules, ros.modules()), \
                mock.patch.object(BrightnessWatch, "run", autospec=True, side_effect=ending) as run:
            code = main(["--topic", "/Go2/rgb"])
        return code, run.call_args.args

    def test_watches_the_topic_until_ctrl_c(self):
        ros = FakeRos(ok=True)
        code, (watch, taker, sleep) = self.run_main(ros, KeyboardInterrupt())
        self.assertEqual(0, code)
        self.assertIs(sys.stdout, watch.output)
        self.assertEqual((ros.node, "sensor_msgs.msg.Image", "/Go2/rgb", "rclpy.spin_once"),
                         (taker.node, taker.image_type, taker.topic, taker.spin_once))
        self.assertEqual(time.monotonic, taker.clock)
        self.assertEqual(time.sleep, sleep)
        self.assertEqual(["init", "node brightness_check", "destroy node", "shutdown"], ros.calls)

    def test_an_already_shut_down_ros_is_not_shut_down_again(self):
        ros = FakeRos(ok=False)
        self.assertEqual(0, self.run_main(ros, None)[0])
        self.assertEqual(["init", "node brightness_check", "destroy node"], ros.calls)

    def test_a_failure_is_raised_after_cleaning_up(self):
        ros = FakeRos(ok=True)
        with self.assertRaises(RuntimeError):
            self.run_main(ros, RuntimeError("no such topic type"))
        self.assertEqual(["init", "node brightness_check", "destroy node", "shutdown"], ros.calls)

    def test_runs_as_a_script(self):
        with mock.patch("sys.argv", ["brightness.py", "--help"]), mock.patch("sys.stdout", io.StringIO()) as out, \
                self.assertRaises(SystemExit) as exit_context:
            runpy.run_path(str(Path(__file__).resolve().parent / "brightness.py"), run_name="__main__")
        self.assertEqual(0, exit_context.exception.code)
        self.assertIn("Warn when a colour topic's frames are overexposed.", out.getvalue())


if __name__ == "__main__":
    unittest.main()
