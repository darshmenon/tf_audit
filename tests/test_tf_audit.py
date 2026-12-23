import contextlib
import io
import json
import os
import sys
import tempfile
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

import tf_audit
from tf_audit import Transform

SAMPLE = os.path.join(ROOT, "samples", "broken.json")


def edge(parent, child, stamp=10.0, received=10.0, static=False):
    return Transform(parent, child, stamp, received, static)


def run(*argv):
    out, err = io.StringIO(), io.StringIO()
    with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
        code = tf_audit.main(list(argv))
    return code, out.getvalue(), err.getvalue()


class ChecksTest(unittest.TestCase):
    def test_clean_tree(self):
        tree = [edge("map", "odom"), edge("odom", "base_link"),
                edge("base_link", "laser", 0.0, static=True)]
        self.assertEqual(tf_audit.audit(tree, 10.0, root="map"), [])

    def test_duplicate_parent(self):
        found = tf_audit.find_duplicate_parents(
            [edge("a", "c"), edge("b", "c"), edge("a", "c")])
        self.assertEqual([f.frame for f in found], ["c"])

    def test_loops(self):
        tree = [edge("a", "b"), edge("b", "c"), edge("c", "a"),
                edge("c", "leaf"), edge("x", "x")]
        found = tf_audit.find_loops(tree)
        self.assertEqual([f.message for f in found],
                         ["loop through: a, b, c", "loop through: x"])

    def test_stale_ignores_static(self):
        tree = [edge("a", "b", stamp=5.0),
                edge("a", "c", stamp=0.0, static=True)]
        found = tf_audit.find_stale(tree, 10.0, 1.0)
        self.assertEqual([f.frame for f in found], ["b"])

    def test_time_jump_backwards_and_forwards(self):
        back = [edge("a", "b", 10, 10), edge("a", "b", 9, 11)]
        forward = [edge("a", "b", 10, 10), edge("a", "b", 20, 11)]
        for tree in (back, forward):
            self.assertEqual(len(tf_audit.find_time_jumps(tree, 1.0)), 1)

    def test_publish_gap_is_not_a_jump(self):
        tree = [edge("a", "b", 10, 10), edge("a", "b", 40, 40)]
        self.assertEqual(tf_audit.find_time_jumps(tree, 1.0), [])

    def test_future_stamp(self):
        tree = [edge("a", "b", stamp=13.0), edge("a", "c", stamp=11.0),
                edge("a", "d", stamp=99.0, static=True)]
        found = tf_audit.find_future(tree, 1.0)
        self.assertEqual([f.frame for f in found], ["b"])

    def test_static_conflict(self):
        tree = [edge("a", "b"), edge("a", "b", static=True), edge("a", "c")]
        found = tf_audit.find_static_conflicts(tree)
        self.assertEqual([f.frame for f in found], ["b"])

    def test_ignore(self):
        tree = [edge("base_link", "wheel_l", stamp=1.0),
                edge("tool0", "gripper", static=True)]
        self.assertEqual(len(tf_audit.audit(tree, 10.0)), 2)
        self.assertEqual(tf_audit.audit(
            tree, 10.0, ignore=["wheel_*", "tool0", "gripper"]), [])

    def test_missing_base(self):
        found = tf_audit.find_base_problems([edge("a", "b")], "base_link")
        self.assertIn("missing", found[0].message)

    def test_wrong_root(self):
        tree = [edge("odom", "base_link")]
        found = tf_audit.find_base_problems(tree, "base_link", root="map")
        self.assertIn("expected 'map'", found[0].message)


class CommandTest(unittest.TestCase):
    def test_sample_finds_every_problem(self):
        code, out, _ = run("--dump", SAMPLE, "--json")
        self.assertEqual(code, 1)
        found = {(f["check"], f["frame"]) for f in json.loads(out)["findings"]}
        self.assertEqual(found, {
            ("duplicate_parent", "camera_link"), ("loop", "sensor_a"),
            ("stale", "imu"), ("time_jump", "base_link"),
            ("base_frame", "gripper"), ("base_frame", "sensor_a")})

    def test_dump_round_trip(self):
        transforms, end = tf_audit.load_dump(SAMPLE)
        with tempfile.TemporaryDirectory() as folder:
            path = os.path.join(folder, "copy.json")
            tf_audit.save_dump(path, transforms, end)
            self.assertEqual(tf_audit.load_dump(path), (transforms, end))

    def test_echo_input(self):
        def message(parent, child, sec):
            return ("transforms:\n- header:\n    stamp:\n"
                    f"      sec: {sec}\n      nanosec: 500000000\n"
                    f"    frame_id: {parent}\n  child_frame_id: {child}\n"
                    "---\n")
        with tempfile.TemporaryDirectory() as folder:
            moving = os.path.join(folder, "tf.txt")
            fixed = os.path.join(folder, "static.txt")
            with open(moving, "w") as handle:
                lost = "A message was lost!!!\n\ttotal count: 1---\n"
                handle.write(lost + message("odom", "base_link", 10) + lost
                             + message("base_link", "imu", 10)
                             + message("odom", "base_link", 15)
                             + "transforms:\n- header:\n")   # cut off
            with open(fixed, "w") as handle:
                handle.write(message("base_link", "laser", 0))
            transforms, end = tf_audit.load_echo(moving, fixed)
            self.assertEqual((len(transforms), end), (4, 15.5))
            code, out, _ = run("--echo", moving, "--echo-static", fixed)
            self.assertEqual(code, 1)
            self.assertIn("'base_link' -> 'imu' is 5.00 s old", out)
            open(fixed, "w").close()
            self.assertEqual(
                run("--echo", moving, "--echo-static", fixed)[0], 2)
            with open(moving, "w") as handle:
                handle.write("data: 1\n---\n")
            self.assertEqual(run("--echo", moving)[0], 2)

    def test_bad_input(self):
        with tempfile.TemporaryDirectory() as folder:
            path = os.path.join(folder, "bad.json")
            for text in ("nope", "[]", '{"transforms": [{}]}',
                         '{"transforms": []}'):
                with open(path, "w") as handle:
                    handle.write(text)
                self.assertEqual(run("--dump", path)[0], 2, text)
        self.assertEqual(run("--dump", "/does/not/exist")[0], 2)


if __name__ == "__main__":
    unittest.main()
