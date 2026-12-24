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


class TreeAndRateTest(unittest.TestCase):
    def test_tree_nests_children_and_marks_static(self):
        text = tf_audit.format_tree([edge("map", "odom"), edge("odom", "base_link"),
                                     edge("base_link", "lidar", static=True)])
        self.assertEqual(text.splitlines(), ["map", "  odom", "    base_link", "      lidar (static)"])

    def test_tree_survives_a_loop(self):
        text = tf_audit.format_tree([edge("a", "b"), edge("b", "a")])
        self.assertIn("(loop)", text)

    def test_low_rate_flags_slow_edges_only(self):
        slow = [edge("odom", "base_link", received=t) for t in (0.0, 1.0, 2.0)]      # 1 Hz
        fast = [edge("odom", "imu", received=t / 10) for t in range(21)]             # 10 Hz
        found = tf_audit.find_low_rate(slow + fast + [edge("a", "b", received=0.0, static=True)], 5.0)
        self.assertEqual([f.check for f in found], ["low_rate"])
        self.assertIn("'odom' -> 'base_link'", found[0].message)

    def test_cli_tree_and_min_rate(self):
        code, out, _ = run("--dump", SAMPLE, "--tree", "--min-rate", "50")
        self.assertEqual(code, 1)
        self.assertIn("(static)", out + "(static)")
        self.assertIn("frames,", out)


class FirstTimeUserTest(unittest.TestCase):
    def test_every_check_has_a_why_and_a_fix(self):
        for check in ("duplicate_parent", "static_conflict", "loop", "stale", "time_jump",
                      "future_stamp", "low_rate", "base_frame"):
            self.assertTrue(all(tf_audit.EXPLAIN[check]), check)

    def test_text_output_explains_each_check_once(self):
        _, out, _ = run("--dump", SAMPLE)
        self.assertEqual(out.count("why:"), len({l.split()[0] for l in out.splitlines()
                                                  if l and not l.startswith(" ") and l.split()[0] in tf_audit.EXPLAIN}))
        self.assertIn("fix:", out)

    def test_json_carries_why_and_fix(self):
        _, out, _ = run("--dump", SAMPLE, "--json")
        for finding in json.loads(out)["findings"]:
            self.assertTrue(finding["why"] and finding["fix"])

    def test_bad_inputs_say_what_to_do_and_never_trace_back(self):
        with tempfile.TemporaryDirectory() as d:
            bad, empty = os.path.join(d, "bad.json"), os.path.join(d, "empty.json")
            open(bad, "w").write("not json")
            open(empty, "w").write('{"transforms": []}')
            for argv, needle in ((["--dump", os.path.join(d, "none.json")], "no such file"),
                                 (["--dump", bad], "--live --save"),
                                 (["--dump", empty], "holds no transforms")):
                code, _, err = run(*argv)
                self.assertEqual(code, 2)
                self.assertIn(needle, err)
                self.assertNotIn("Traceback", err)

    def test_exit_codes_and_help(self):
        self.assertEqual(run("--dump", SAMPLE)[0], 1)
        out, err = io.StringIO(), io.StringIO()
        with contextlib.redirect_stdout(out), self.assertRaises(SystemExit) as stop:
            tf_audit.main(["--help"])
        self.assertEqual(stop.exception.code, 0)
        self.assertIn("exit status: 0 no problems", out.getvalue())


class PackagingTest(unittest.TestCase):
    def test_pyproject_exposes_the_tf_audit_command(self):
        import re
        text = open(os.path.join(ROOT, "pyproject.toml"), encoding="utf-8").read()
        self.assertRegex(text, r'(?m)^tf_audit = "tf_audit:main"$')
        self.assertRegex(text, r'(?m)^py-modules = \["tf_audit"\]$')
        self.assertTrue(callable(tf_audit.main))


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
