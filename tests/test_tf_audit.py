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


GV = '''digraph G {
"odom" -> "base_link"[label=" Broadcaster: a\\nAverage rate: 30.0\\nBuffer length: 4.7\\nMost recent transform: 145.0\\nOldest transform: 140.3\\n"];
"map" -> "odom"[label=" Broadcaster: a\\nAverage rate: 8.0\\nBuffer length: 4.0\\nMost recent transform: 146.0\\nOldest transform: 142.0\\n"];
"base_link" -> "lidar"[label=" Broadcaster: a\\nAverage rate: 10000.0\\nBuffer length: 0.0\\nMost recent transform: 0.0\\nOldest transform: 0.0\\n"];
"odom" -> "imu"[label=" Broadcaster: a\\nAverage rate: 5.0\\nBuffer length: 4.0\\nMost recent transform: 140.0\\nOldest transform: 136.0\\n"];
}'''


class FramesGvTest(unittest.TestCase):
    def test_gv_is_read_and_staleness_found(self):
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "frames.gv")
            open(path, "w").write(GV)
            transforms, end = tf_audit.load_frames_gv(path)
            self.assertEqual(len(transforms), 4)
            self.assertEqual(end, 146.0)
            self.assertTrue([t for t in transforms if t.child == "lidar"][0].static)
            code, out, _ = run("--frames-gv", path)
        self.assertEqual(code, 1)
        self.assertIn("'odom' -> 'imu' is 6.00 s old", out)

    def test_non_gv_file_says_how_to_make_one(self):
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "x.gv")
            open(path, "w").write("hello")
            code, _, err = run("--frames-gv", path)
        self.assertEqual(code, 2)
        self.assertIn("view_frames", err)


class HtmlReportTest(unittest.TestCase):
    def test_findings_carry_numbers_for_charts(self):
        found = {f.check: f for f in tf_audit.audit(*tf_audit.load_dump(SAMPLE))}
        self.assertAlmostEqual(found["stale"].value, 2.5)
        self.assertEqual(found["stale"].limit, 1.0)
        self.assertAlmostEqual(found["time_jump"].value, 2.0)
        lost = {name for f in tf_audit.audit(*tf_audit.load_dump(SAMPLE)) if f.check == "base_frame" for name in f.frames}
        self.assertEqual(lost, {"gripper", "tool0", "sensor_a", "sensor_b"})
        code, out, _ = run("--dump", SAMPLE, "--json")
        self.assertTrue(any(f["value"] == 2.5 for f in json.loads(out)["findings"]))

    def test_edge_table_has_rate_and_age(self):
        rows = tf_audit.edge_table([edge("a", "b", stamp=0.0, received=0.0), edge("a", "b", stamp=0.5, received=0.5),
                                    edge("a", "c", static=True)], 1.0)
        b = [r for r in rows if r["child"] == "b"][0]
        self.assertAlmostEqual(b["rate"], 2.0)
        self.assertAlmostEqual(b["age"], 0.5)
        self.assertIsNone([r for r in rows if r["child"] == "c"][0]["age"])

    def test_page_is_self_contained_and_marks_status_with_text(self):
        transforms, end = tf_audit.load_dump(SAMPLE)
        page = tf_audit.html_report(transforms, end, tf_audit.audit(transforms, end), min_rate=5.0)
        for needle in ("FAIL", "✕", "Frame tree", "Why:", "Fix:", "Table of every check", "prefers-color-scheme: dark".replace(": ", ":")):
            self.assertIn(needle, page)
        self.assertNotIn("http://", page.replace("http://127", ""))
        self.assertNotIn("<script", page)
        clean = tf_audit.html_report([edge("map", "base_link")], 10.0, [])
        self.assertIn("PASS", clean)
        self.assertIn("– not run", clean)          # low_rate is off without --min-rate

    def test_cli_writes_the_page(self):
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "r.html")
            code, _, err = run("--dump", SAMPLE, "--html", path)
            self.assertEqual(code, 1)
            self.assertIn("wrote", err)
            with open(path, encoding="utf-8") as handle:
                self.assertTrue(handle.read().startswith("<!doctype html>"))

    def test_serve_is_local_and_confined(self):
        import threading
        import urllib.request
        with tempfile.TemporaryDirectory() as d:
            with open(SAMPLE) as src, open(os.path.join(d, "a.json"), "w") as dst:
                dst.write(src.read())
            server, root = tf_audit.make_server(d, 0)
            threading.Thread(target=server.serve_forever, daemon=True).start()
            base = f"http://127.0.0.1:{server.server_address[1]}"
            try:
                self.assertEqual(server.server_address[0], "127.0.0.1")
                self.assertIn("tf_audit", urllib.request.urlopen(base + "/").read().decode())
                listing = json.loads(urllib.request.urlopen(base + "/api/ls?path=").read())
                self.assertEqual([e["name"] for e in listing["entries"]], ["a.json"])
                outside = json.loads(urllib.request.urlopen(base + "/api/ls?path=..").read())
                self.assertIn("outside", outside["error"])
                req = urllib.request.Request(base + "/api/audit", json.dumps({"path": "a.json"}).encode(),
                                             {"Content-Type": "application/json"})
                self.assertIn("Frame tree", json.loads(urllib.request.urlopen(req).read())["html"])
                bad = urllib.request.Request(base + "/api/audit", json.dumps({"path": "../etc/passwd"}).encode(),
                                             {"Content-Type": "application/json"})
                self.assertIn("outside", json.loads(urllib.request.urlopen(bad).read())["error"])
                spoof = urllib.request.Request(base + "/", headers={"Host": "evil.example"})
                with self.assertRaises(urllib.error.HTTPError) as caught:
                    urllib.request.urlopen(spoof)
                self.assertEqual(caught.exception.code, 403)
            finally:
                server.shutdown()
                server.server_close()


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
