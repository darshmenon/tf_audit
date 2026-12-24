#!/usr/bin/env python3
"""Audit a ROS 2 TF tree from live topics or a saved dump."""

import argparse
import fnmatch
import json
import math
import sys
from dataclasses import asdict, dataclass


@dataclass(frozen=True)
class Transform:
    parent: str
    child: str
    stamp: float      # header stamp, seconds
    received: float   # node clock time on arrival, seconds
    static: bool = False


@dataclass(frozen=True)
class Finding:
    check: str
    frame: str
    message: str


# why each check matters and what to do about it; printed once per check and added to --json
EXPLAIN = {
    "duplicate_parent": ("a frame with two parents is not a tree; tf2 jumps between them and the robot pose flickers",
                         "find the two nodes publishing it (`ros2 topic echo /tf`) and stop one, or rename a frame"),
    "static_conflict": ("a frame on both /tf and /tf_static gets two different poses, so lookups are unpredictable",
                        "publish each transform from one place only, static or dynamic"),
    "loop": ("tf2 cannot look up a transform through a loop, so everything using these frames fails",
             "remove or reverse one of the listed edges"),
    "stale": ("a transform that stopped updating makes tf2 extrapolate or fail, and nodes report 'transform not available'",
              "check that the publisher is running (a crashed driver or localisation node is the usual cause)"),
    "time_jump": ("stamps that go backwards or leap forward make tf2 clear its buffer and drop lookups",
                  "check for a restarting node, mixed sim and wall clocks, or machines with unsynchronised clocks"),
    "future_stamp": ("a stamp ahead of the clock makes receivers wait or reject the transform",
                     "synchronise clocks (chrony), or raise --max-future if a node post-dates on purpose"),
    "low_rate": ("a slow transform makes anything that needs a fresh pose lag or time out",
                 "raise the publisher rate or check CPU load and network"),
    "base_frame": ("frames not connected to the base frame cannot be transformed into it, so sensors there are unusable",
                   "publish the missing link (a static_transform_publisher or the robot_state_publisher), or pass --base/--ignore"),
}


def find_duplicate_parents(transforms):
    parents = {}
    for t in transforms:
        parents.setdefault(t.child, set()).add(t.parent)
    return [
        Finding("duplicate_parent", child,
                f"'{child}' has {len(found)} parents: {', '.join(sorted(found))}")
        for child, found in sorted(parents.items()) if len(found) > 1
    ]


def find_static_conflicts(transforms):
    static = {t.child for t in transforms if t.static}
    dynamic = {t.child for t in transforms if not t.static}
    return [
        Finding("static_conflict", child,
                f"'{child}' is published on both /tf and /tf_static")
        for child in sorted(static & dynamic)
    ]


def find_loops(transforms):
    """Report each group of frames that are ancestors of one another."""
    children = {}
    for t in transforms:
        children.setdefault(t.parent, set()).add(t.child)

    def descendants(frame):
        seen, todo = set(), [frame]
        while todo:
            for child in children.get(todo.pop(), ()):
                if child not in seen:
                    seen.add(child)
                    todo.append(child)
        return seen

    below = {frame: descendants(frame) for frame in children}
    findings, reported = [], set()
    for frame in sorted(below):
        if frame in reported or frame not in below[frame]:
            continue
        group = sorted(f for f in below[frame] if frame in below.get(f, ()))
        reported.update(group)
        findings.append(Finding("loop", group[0],
                                f"loop through: {', '.join(group)}"))
    return findings


def find_stale(transforms, end_time, max_age):
    newest = {}
    for t in transforms:
        if not t.static:
            edge = (t.parent, t.child)
            newest[edge] = max(t.stamp, newest.get(edge, t.stamp))
    return [
        Finding("stale", child,
                f"'{parent}' -> '{child}' is {end_time - stamp:.2f} s old "
                f"(limit {max_age:g} s)")
        for (parent, child), stamp in sorted(newest.items())
        if end_time - stamp > max_age
    ]


def find_time_jumps(transforms, max_jump):
    """Stamps that go backwards, or advance far more than the clock did."""
    previous, back, ahead = {}, {}, {}
    for t in transforms:
        if t.static:
            continue
        edge = (t.parent, t.child)
        if edge in previous:
            last = previous[edge]
            step = t.stamp - last.stamp
            drift = step - (t.received - last.received)
            if step < 0:
                back.setdefault(edge, []).append(step)
            elif drift > max_jump:
                ahead.setdefault(edge, []).append(drift)
        previous[edge] = t
    findings = []
    for parent, child in sorted(back.keys() | ahead.keys()):
        parts = []
        if (parent, child) in back:
            sizes = back[parent, child]
            parts.append(f"back {len(sizes)} time(s), worst {min(sizes):.3f} s")
        if (parent, child) in ahead:
            sizes = ahead[parent, child]
            parts.append(
                f"ahead {len(sizes)} time(s), worst +{max(sizes):.3f} s")
        findings.append(Finding(
            "time_jump", child,
            f"'{parent}' -> '{child}' jumped {'; '.join(parts)}"))
    return findings


def find_future(transforms, max_future):
    """Stamps ahead of the clock on arrival, usually from unsynced machines."""
    worst = {}
    for t in transforms:
        if not t.static and t.stamp - t.received > max_future:
            edge = (t.parent, t.child)
            worst[edge] = max(worst.get(edge, 0.0), t.stamp - t.received)
    return [
        Finding("future_stamp", child,
                f"'{parent}' -> '{child}' is stamped up to {ahead:.3f} s ahead "
                f"of the clock (limit {max_future:g} s)")
        for (parent, child), ahead in sorted(worst.items())
    ]


def find_low_rate(transforms, min_rate):
    """/tf edges published slower than min_rate Hz, from the arrival times of their messages (static edges skipped)."""
    times = {}
    for t in transforms:
        if not t.static:
            times.setdefault((t.parent, t.child), []).append(t.received)
    out = []
    for (parent, child), got in sorted(times.items()):
        span = max(got) - min(got)
        if len(got) >= 2 and span > 0:
            rate = (len(got) - 1) / span
            if rate < min_rate:
                out.append(Finding("low_rate", child, f"'{parent}' -> '{child}' publishes at {rate:.1f} Hz (limit {min_rate:g} Hz)"))
    return out


def format_tree(transforms, marks=()):
    """Frame hierarchy as indented text. `(static)` marks a /tf_static edge; frames in `marks` get a '!'."""
    parents, static, kids = {}, {}, {}
    for t in transforms:
        parents.setdefault(t.child, t.parent)
        static[t.child] = static.get(t.child, True) and t.static
        kids.setdefault(t.parent, set()).add(t.child)
    frames = {f for t in transforms for f in (t.parent, t.child)}
    roots = sorted(f for f in frames if f not in parents)
    lines, seen = [], set()

    def walk(frame, depth):
        if frame in seen:
            lines.append("  " * depth + f"{frame} (loop)")
            return
        seen.add(frame)
        tag = (" (static)" if static.get(frame) else "") + (" !" if frame in marks else "")
        lines.append("  " * depth + frame + tag)
        for child in sorted(kids.get(frame, ())):
            walk(child, depth + 1)

    for root in roots:
        walk(root, 0)
    for frame in sorted(frames - seen):          # only reachable through a loop
        walk(frame, 0)
    return "\n".join(lines)


def connected_groups(transforms):
    """Sets of frames that are linked to each other, ignoring direction."""
    links = {}
    for t in transforms:
        links.setdefault(t.parent, set()).add(t.child)
        links.setdefault(t.child, set()).add(t.parent)
    groups, seen = [], set()
    for start in sorted(links):
        if start in seen:
            continue
        group, todo = {start}, [start]
        while todo:
            for other in links[todo.pop()]:
                if other not in group:
                    group.add(other)
                    todo.append(other)
        seen |= group
        groups.append(group)
    return groups


def find_base_problems(transforms, base, root=None, ignored=lambda f: False):
    groups = connected_groups(transforms)
    home = next((g for g in groups if base in g), None)
    if home is None:
        return [Finding("base_frame", base, f"base frame '{base}' is missing")]
    findings = []
    for group in groups:
        lost = sorted(f for f in group if not ignored(f))
        if group is not home and lost:
            findings.append(Finding(
                "base_frame", lost[0],
                f"not connected to '{base}': {', '.join(lost)}"))
    if root is not None:
        has_parent = {t.child for t in transforms}
        roots = sorted(home - has_parent)
        if roots != [root]:
            actual = ", ".join(roots) if roots else "none (loop)"
            findings.append(Finding(
                "base_frame", base,
                f"root above '{base}' is {actual}, expected '{root}'"))
    return findings


def audit(transforms, end_time, base="base_link", root=None,
          max_age=1.0, max_jump=1.0, max_future=1.0, ignore=()):
    """`ignore` holds frame name patterns, such as 'wheel_*'."""
    def ignored(frame):
        return any(fnmatch.fnmatchcase(frame, p) for p in ignore)

    timed = [t for t in transforms if not ignored(t.child)]
    return (find_duplicate_parents(transforms)
            + find_static_conflicts(transforms)
            + find_loops(transforms)
            + find_stale(timed, end_time, max_age)
            + find_time_jumps(timed, max_jump)
            + find_future(timed, max_future)
            + find_base_problems(transforms, base, root, ignored))


def load_dump(path):
    """Return (transforms, end_time). Raises ValueError on a bad dump."""
    with open(path, encoding="utf-8") as handle:
        try:
            data = json.load(handle)
        except ValueError as error:
            raise ValueError(
                f"{path} is not a JSON dump ({error}). Make one with "
                "`tf_audit.py --live --save tf_dump.json`, or try samples/broken.json; "
                "for `ros2 topic echo` text use --echo instead") from error
    try:
        transforms = [
            Transform(str(r["parent"]).lstrip("/"), str(r["child"]).lstrip("/"),
                      float(r["stamp"]), float(r["received"]),
                      bool(r.get("static", False)))
            for r in data["transforms"]
        ]
        end_time = data.get("end_time")
        if end_time is None:
            end_time = max((t.received for t in transforms), default=0.0)
        return transforms, float(end_time)
    except (KeyError, TypeError, AttributeError) as error:
        raise ValueError(
            f"{path} is JSON but not a tf_audit dump (missing {error}). It needs "
            '{"transforms": [{"parent", "child", "stamp", "received"}]}; see "Dump format" in the README') from error


def load_echo(path, static_path=None):
    """Return (transforms, end_time) from saved `ros2 topic echo` output.

    Echo output has no arrival times, so each stamp stands in for one.
    """
    import yaml

    loader = getattr(yaml, "CSafeLoader", yaml.SafeLoader)
    transforms = []
    for name, static in ((path, False), (static_path, True)):
        if name is None:
            continue
        with open(name, encoding="utf-8") as handle:
            lines = handle.read().splitlines()
        message, before = [], len(transforms)
        # Only messages closed by '---' are read: a cut-off last one is dropped.
        for line in lines:
            if line != "---":
                # Skips notices such as "A message was lost!!!" before it.
                if message or line.startswith("transforms:"):
                    message.append(line)
                continue
            if not message:
                continue
            try:
                data = yaml.load("\n".join(message), Loader=loader)
                for item in data["transforms"]:
                    header = item["header"]
                    stamp = (header["stamp"]["sec"]
                             + header["stamp"]["nanosec"] * 1e-9)
                    transforms.append(Transform(
                        str(header["frame_id"]).lstrip("/"),
                        str(item["child_frame_id"]).lstrip("/"),
                        stamp, stamp, static))
            except (yaml.YAMLError, KeyError, TypeError,
                    AttributeError) as error:
                raise ValueError(
                    f"{name}: not echoed TF messages: {error!r}") from error
            message = []
        if len(transforms) == before:
            raise ValueError(f"{name}: no echoed TF messages in this file")
    end_time = max((t.stamp for t in transforms if not t.static), default=0.0)
    return transforms, end_time


def save_dump(path, transforms, end_time):
    with open(path, "w", encoding="utf-8") as handle:
        json.dump({"end_time": end_time,
                   "transforms": [asdict(t) for t in transforms]},
                  handle, indent=1)
        handle.write("\n")


def record_live(duration, use_sim_time=False, tf_topic="/tf",
                static_topic="/tf_static"):
    """Listen for `duration` wall seconds. Needs a sourced ROS 2 setup."""
    import time

    import rclpy
    from rclpy.parameter import Parameter
    from rclpy.qos import (DurabilityPolicy, QoSProfile, ReliabilityPolicy)
    from tf2_msgs.msg import TFMessage

    rclpy.init()
    node = rclpy.create_node(
        "tf_audit",
        parameter_overrides=[Parameter("use_sim_time", value=use_sim_time)])
    transforms = []

    def now():
        return node.get_clock().now().nanoseconds * 1e-9

    def collect(static):
        def callback(message):
            received = now()
            for item in message.transforms:
                stamp = item.header.stamp
                transforms.append(Transform(
                    item.header.frame_id.lstrip("/"),
                    item.child_frame_id.lstrip("/"),
                    stamp.sec + stamp.nanosec * 1e-9, received, static))
        return callback

    node.create_subscription(
        TFMessage, tf_topic, collect(False),
        QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT))
    node.create_subscription(
        TFMessage, static_topic, collect(True),
        QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
                   durability=DurabilityPolicy.TRANSIENT_LOCAL))
    try:
        deadline = time.monotonic() + duration
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        return transforms, now()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def positive(text):
    value = float(text)
    if not (math.isfinite(value) and value > 0):
        raise argparse.ArgumentTypeError("must be a positive number")
    return value


def main(argv=None):
    parser = argparse.ArgumentParser(
        description=__doc__,
        epilog="examples:\n"
               "  tf_audit.py --dump samples/broken.json      try it, no ROS needed\n"
               "  tf_audit.py --live --duration 5             audit a running robot\n"
               "  tf_audit.py --dump d.json --json            machine-readable, for CI\n"
               "exit status: 0 no problems, 1 problems found, 2 no usable input",
        formatter_class=argparse.RawDescriptionHelpFormatter)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--dump", help="audit a saved dump")
    source.add_argument("--live", action="store_true",
                        help="listen to /tf and /tf_static")
    source.add_argument("--echo",
                        help="audit saved `ros2 topic echo /tf` output")
    parser.add_argument("--echo-static",
                        help="with --echo: saved /tf_static echo output")
    parser.add_argument("--ignore", action="append", default=[],
                        metavar="PATTERN",
                        help="frames allowed to be stale or separate")
    parser.add_argument("--base", default="base_link",
                        help="frame that must exist and connect to all others")
    parser.add_argument("--root", help="frame expected at the top of the tree")
    parser.add_argument("--max-age", type=positive, default=1.0,
                        help="stale limit in seconds (default 1)")
    parser.add_argument("--max-jump", type=positive, default=1.0,
                        help="forward time jump limit in seconds (default 1)")
    parser.add_argument("--max-future", type=positive, default=1.0,
                        help="limit for stamps ahead of the clock (default 1)")
    parser.add_argument("--duration", type=positive, default=5.0,
                        help="live listening time in seconds (default 5)")
    parser.add_argument("--save", help="live: also write what was heard")
    parser.add_argument("--use-sim-time", action="store_true")
    parser.add_argument("--tf-topic", default="/tf")
    parser.add_argument("--static-topic", default="/tf_static")
    parser.add_argument("--min-rate", type=positive, default=None,
                        help="also report /tf edges publishing slower than this many Hz (off by default)")
    parser.add_argument("--tree", action="store_true", help="print the frame tree first")
    parser.add_argument("--json", action="store_true", help="JSON report")
    args = parser.parse_args(argv)
    if args.save and not args.live:
        parser.error("--save needs --live")
    if args.echo_static and not args.echo:
        parser.error("--echo-static needs --echo")

    try:
        if args.live:
            transforms, end_time = record_live(
                args.duration, args.use_sim_time,
                args.tf_topic, args.static_topic)
            if args.save:
                save_dump(args.save, transforms, end_time)
        elif args.echo:
            transforms, end_time = load_echo(args.echo, args.echo_static)
        else:
            transforms, end_time = load_dump(args.dump)
    except ImportError as error:
        if args.live:
            print(f"error: --live needs ROS 2 ({error}). Run `source /opt/ros/<distro>/setup.bash` first, "
                  "or audit a saved file with --dump (no ROS needed)", file=sys.stderr)
        else:
            print(f"error: --echo needs PyYAML ({error}). Run `pip install pyyaml`, "
                  "or use --dump (no extra packages)", file=sys.stderr)
        return 2
    except FileNotFoundError as error:
        print(f"error: cannot open {error.filename}: no such file. Check the path, "
              "or try samples/broken.json from the repo", file=sys.stderr)
        return 2
    except (OSError, ValueError) as error:
        print(f"error: {error}", file=sys.stderr)
        return 2
    if not transforms:
        if args.live:
            print("error: no transforms received. Is a robot or simulator publishing "
                  f"{args.tf_topic}? Check `ros2 topic list`, that ROS_DOMAIN_ID matches, "
                  "use --use-sim-time for a simulator, --tf-topic for a namespace, "
                  "or audit a saved file with --dump", file=sys.stderr)
        else:
            print("error: the input holds no transforms (empty file?). Record one with "
                  "`tf_audit.py --live --save tf_dump.json`", file=sys.stderr)
        return 2

    findings = audit(transforms, end_time, args.base, args.root,
                     args.max_age, args.max_jump, args.max_future, args.ignore)
    if args.min_rate:
        findings += find_low_rate(transforms, args.min_rate)
    frames = {f for t in transforms for f in (t.parent, t.child)}
    if args.tree and not args.json:
        print(format_tree(transforms))
        print()
    if args.json:
        rows = []
        for f in findings:
            row = asdict(f)
            row["why"], row["fix"] = EXPLAIN.get(f.check, ("", ""))
            rows.append(row)
        print(json.dumps({"frames": len(frames), "findings": rows}, indent=2))
    else:
        explained = set()
        for finding in findings:
            print(f"{finding.check:<17} {finding.message}")
            if finding.check not in explained and finding.check in EXPLAIN:
                explained.add(finding.check)
                why, fix = EXPLAIN[finding.check]
                print(f"{'':<17}   why: {why}")
                print(f"{'':<17}   fix: {fix}")
        print(f"{len(frames)} frames, {len(transforms)} transforms, "
              f"{len(findings)} problem(s)")
    return 1 if findings else 0


if __name__ == "__main__":
    sys.exit(main())
