#!/usr/bin/env python3
"""Audit a ROS 2 TF tree from live topics or a saved dump."""

import argparse
import fnmatch
import html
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
    value: float = None     # the measured number (seconds or Hz), when the check has one
    limit: float = None     # the limit it was compared with
    frames: tuple = ()      # every frame the finding is about (used to mark the tree)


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
                f"(limit {max_age:g} s)", end_time - stamp, max_age)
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
            f"'{parent}' -> '{child}' jumped {'; '.join(parts)}",
            max([abs(x) for x in back.get((parent, child), [])]
                + list(ahead.get((parent, child), []))), max_jump))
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
                f"of the clock (limit {max_future:g} s)", ahead, max_future)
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
                out.append(Finding("low_rate", child, f"'{parent}' -> '{child}' publishes at {rate:.1f} Hz (limit {min_rate:g} Hz)",
                               rate, min_rate))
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


def edge_table(transforms, end_time):
    """One row per edge: messages heard, publish rate in Hz (None under two messages) and age of the newest stamp."""
    rows = {}
    for t in transforms:
        r = rows.setdefault((t.parent, t.child), dict(parent=t.parent, child=t.child, static=t.static, n=0,
                                                      first=t.received, last=t.received, newest=t.stamp))
        r["n"] += 1
        r["first"], r["last"] = min(r["first"], t.received), max(r["last"], t.received)
        r["newest"] = max(r["newest"], t.stamp)
        r["static"] = r["static"] and t.static
    out = []
    for key in sorted(rows):
        r = rows[key]
        span = r["last"] - r["first"]
        out.append(dict(parent=r["parent"], child=r["child"], static=r["static"], messages=r["n"],
                        rate=(r["n"] - 1) / span if r["n"] >= 2 and span > 0 and not r["static"] else None,
                        age=None if r["static"] else end_time - r["newest"]))
    return out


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
                f"not connected to '{base}': {', '.join(lost)}", frames=tuple(lost)))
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


def load_frames_gv(path):
    """Return (transforms, end_time) from the .gv file `ros2 run tf2_tools view_frames` writes.

    Each edge keeps its newest stamp. An edge with 'Average rate: 10000' and stamp 0 is a static transform.
    The file holds one sample per edge, so only structure and staleness can be checked, not time jumps or rates."""
    import re
    with open(path, encoding="utf-8") as handle:
        text = handle.read()
    transforms = []
    for m in re.finditer(r'"([^"]+)"\s*->\s*"([^"]+)"\s*\[label="(.*?)"\]', text, re.S):
        label = m.group(3)
        rate = re.search(r"Average rate:\s*([0-9.]+)", label)
        newest = re.search(r"Most recent transform:\s*([0-9.]+)", label)
        if not (rate and newest):
            continue
        static = float(rate.group(1)) >= 10000.0 and float(newest.group(1)) == 0.0
        stamp = float(newest.group(1))
        transforms.append(Transform(m.group(1).lstrip("/"), m.group(2).lstrip("/"), stamp, stamp, static))
    if not transforms:
        raise ValueError(f"{path} has no view_frames edges. Make one with `ros2 run tf2_tools view_frames` "
                         "(it writes frames_<date>.gv next to the PDF)")
    end_time = max((t.stamp for t in transforms if not t.static), default=0.0)
    return transforms, end_time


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


HTML_STYLE = """
:root{color-scheme:light;--surface:#fcfcfb;--page:#f9f9f7;--ink:#0b0b0b;--ink2:#52514e;--muted:#898781;
--grid:#e1e0d9;--axis:#c3c2b7;--series:#2a78d6;--critical:#d03b3b;--good-text:#006300;--band:rgba(11,11,11,.07)}
@media (prefers-color-scheme:dark){:root:where(:not([data-theme="light"])){color-scheme:dark;--surface:#1a1a19;--page:#0d0d0d;
--ink:#f0efec;--ink2:#c3c2b7;--grid:#2c2c2a;--axis:#383835;--series:#3987e5;--critical:#e66767;--good-text:#0ca30c;--band:rgba(255,255,255,.08)}}
:root[data-theme="dark"]{color-scheme:dark;--surface:#1a1a19;--page:#0d0d0d;--ink:#f0efec;--ink2:#c3c2b7;--grid:#2c2c2a;
--axis:#383835;--series:#3987e5;--critical:#e66767;--good-text:#0ca30c;--band:rgba(255,255,255,.08)}
*{box-sizing:border-box}body{margin:0;background:var(--page);color:var(--ink);font:14px/1.45 system-ui,-apple-system,"Segoe UI",sans-serif}
main{max-width:920px;margin:0 auto;padding:24px 16px 48px}
h1{font-size:20px;margin:0 0 4px}h2{font-size:15px;margin:0 0 2px}
.card{background:var(--surface);border:1px solid var(--grid);border-radius:10px;padding:16px;margin:16px 0}
.sub{color:var(--ink2);margin:0 0 12px;font-size:13px}
.banner{display:flex;gap:10px;align-items:center;font-size:18px;font-weight:600}
.icon{display:inline-flex;width:26px;height:26px;border-radius:50%;align-items:center;justify-content:center;font-size:15px;color:#fff;background:var(--critical)}
.icon.ok{background:#0ca30c}
.row{display:grid;grid-template-columns:minmax(120px,230px) 1fr minmax(120px,190px);gap:10px;align-items:center;padding:4px 0;border-top:1px solid var(--grid)}
.row:first-of-type{border-top:0}
.name{overflow:hidden;text-overflow:ellipsis;white-space:nowrap;font-size:13px}
.track{position:relative;height:16px}
.lim{position:absolute;top:-2px;bottom:-2px;width:2px;background:var(--ink2)}
.bar{position:absolute;top:3px;height:10px;background:var(--series);border-radius:0 4px 4px 0}
.bar.fail{background:var(--critical)}
.val{font-size:12px;color:var(--ink);white-space:nowrap}
.tag{font-weight:600;color:var(--good-text)}.tag.fail{color:var(--critical)}
.finding{border-top:1px solid var(--grid);padding:10px 0}.finding:first-of-type{border-top:0}
.finding code{font-size:12px;background:var(--band);padding:1px 5px;border-radius:4px}
.why,.fix{margin:2px 0 0;color:var(--ink2);font-size:13px}.fix b,.why b{color:var(--ink)}
.tree,.tree ul{list-style:none;margin:0;padding-left:20px;border-left:1px solid var(--axis)}.tree{border-left:0;padding-left:0}
.tree li{padding:2px 0;font-family:ui-monospace,Menlo,Consolas,monospace;font-size:13px}
.bad{color:var(--critical);font-weight:600}.dim{color:var(--ink2)}
table{border-collapse:collapse;width:100%;font-size:12px}th,td{text-align:left;padding:4px 8px;border-top:1px solid var(--grid)}
summary{cursor:pointer;color:var(--ink2)}
@media (max-width:560px){.row{grid-template-columns:1fr;gap:2px}}
"""

CHECKS = [("duplicate_parent", "a frame has two parents"), ("static_conflict", "a frame is on both /tf and /tf_static"),
          ("loop", "frames are ancestors of each other"), ("stale", "newest stamp older than --max-age"),
          ("time_jump", "a stamp goes backwards or leaps forward"), ("future_stamp", "a stamp ahead of the clock"),
          ("low_rate", "publishes slower than --min-rate (only when given)"),
          ("base_frame", "base frame missing, or frames not connected to it")]


def html_report(transforms, end_time, findings, max_age=1.0, min_rate=None, title="tf_audit report"):
    """The audit as one self-contained page: the frame tree with problem frames marked, edge age against --max-age,
    publish rate against --min-rate, each finding with its why and fix, and a table of every check."""
    esc = html.escape
    by_frame = {}
    for f in findings:
        for name in (f.frames or (f.frame,)):
            by_frame.setdefault(name, []).append(f.check)
    edges = edge_table(transforms, end_time)
    parts = [f'<!doctype html><html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">'
             f"<title>{esc(title)}</title><style>{HTML_STYLE}</style></head><body><main><h1>{esc(title)}</h1>"]
    mark, word = ("✓", "PASS") if not findings else ("✕", "FAIL")
    frames = {f for t in transforms for f in (t.parent, t.child)}
    parts.append(f'<div class="card"><div class="banner"><span class="icon{" ok" if not findings else ""}" aria-hidden="true">{mark}</span>'
                 f"<span>{word}: {len(findings)} problem(s) in {len(frames)} frames, {len(edges)} edges</span></div></div>")

    parents, kids = {}, {}
    for t in transforms:
        parents.setdefault(t.child, t.parent)
        kids.setdefault(t.parent, set()).add(t.child)
    static = {(e["parent"], e["child"]) for e in edges if e["static"]}
    seen = set()

    def node(frame):
        if frame in seen:
            return f'<li>{esc(frame)} <span class="dim">(shown above)</span></li>'
        seen.add(frame)
        label = esc(frame)
        if frame in by_frame:
            label = f'<span class="bad">✕ {label}</span> <span class="dim">{esc(", ".join(sorted(set(by_frame[frame]))))}</span>'
        else:
            label = f'<span class="dim">✓</span> {label}'
        if parents.get(frame) and (parents[frame], frame) in static:
            label += ' <span class="dim">(static)</span>'
        sub = "".join(node(c) for c in sorted(kids.get(frame, ())))
        return f"<li>{label}{'<ul>' + sub + '</ul>' if sub else ''}</li>"

    roots = sorted(f for f in frames if f not in parents)
    body = "".join(node(r) for r in roots) + "".join(node(f) for f in sorted(frames - seen))
    parts.append(f'<section class="card"><h2>Frame tree</h2><p class="sub">✕ marks a frame a check complained about, with the check name.</p><ul class="tree">{body}</ul></section>')

    live = [e for e in edges if e["age"] is not None]
    if live:
        top = min(4.0, max(1.25, max(e["age"] / max_age for e in live)))
        parts.append(f'<section class="card"><h2>Age of each edge versus --max-age</h2><p class="sub">The dark line is the limit ({max_age:g} s); a bar past it is a stale transform.</p>')
        for e in sorted(live, key=lambda e: -e["age"]):
            bad = e["age"] > max_age
            tag = '<span class="tag fail">✕ stale</span>' if bad else '<span class="tag">✓ ok</span>'
            parts.append(f'<div class="row"><div class="name">{esc(e["parent"])} → {esc(e["child"])}</div><div class="track">'
                         f'<div class="bar{" fail" if bad else ""}" style="left:0;width:{max(min(max(e["age"], 0) / max_age, top) / top * 100, 0.4):.2f}%"></div>'
                         f'<div class="lim" style="left:{1 / top * 100:.2f}%"></div></div><div class="val">{e["age"]:.2f} s {tag}</div></div>')
        parts.append("</section>")
    timed = [e for e in edges if e["rate"] is not None]
    if timed:
        top = max(e["rate"] for e in timed)
        top = max(top, (min_rate or 0) * 1.3)
        sub = (f"The dark line is --min-rate ({min_rate:g} Hz); a bar short of it is a slow transform." if min_rate
               else "No --min-rate was given, so there is no limit line; rates are from message arrival times.")
        parts.append(f'<section class="card"><h2>Publish rate of each edge</h2><p class="sub">{sub}</p>')
        for e in sorted(timed, key=lambda e: e["rate"]):
            bad = bool(min_rate) and e["rate"] < min_rate
            tag = '<span class="tag fail">✕ slow</span>' if bad else ('<span class="tag">✓ ok</span>' if min_rate else "")
            line = f'<div class="lim" style="left:{min_rate / top * 100:.2f}%"></div>' if min_rate else ""
            parts.append(f'<div class="row"><div class="name">{esc(e["parent"])} → {esc(e["child"])}</div><div class="track">'
                         f'<div class="bar{" fail" if bad else ""}" style="left:0;width:{max(e["rate"] / top * 100, 0.4):.2f}%"></div>{line}</div>'
                         f'<div class="val">{e["rate"]:.1f} Hz {tag}</div></div>')
        parts.append("</section>")
    elif not any(not e["static"] for e in edges) or all(e["messages"] < 2 for e in edges):
        parts.append('<section class="card"><h2>Publish rate of each edge</h2><p class="sub">Not shown: this input holds one sample per edge (a view_frames file or an echo), so rates cannot be measured.</p></section>')

    if findings:
        parts.append('<section class="card"><h2>What was found, why it matters, how to fix it</h2>')
        for f in findings:
            why, fix = EXPLAIN.get(f.check, ("", ""))
            parts.append(f'<div class="finding"><div><code>{esc(f.check)}</code> {esc(f.message)}</div>'
                         f'<p class="why"><b>Why:</b> {esc(why)}</p><p class="fix"><b>Fix:</b> {esc(fix)}</p></div>')
        parts.append("</section>")

    parts.append('<section class="card"><details open><summary>Table of every check</summary><table><tr><th>Result</th><th>Check</th><th>Looks for</th></tr>')
    for name, what in CHECKS:
        n = sum(f.check == name for f in findings)
        if name == "low_rate" and not min_rate:
            res = "– not run"
        else:
            res = f"✕ {n} found" if n else "✓ ok"
        parts.append(f"<tr><td>{res}</td><td>{esc(name)}</td><td>{esc(what)}</td></tr>")
    parts.append("</table></details></section></main></body></html>")
    return "".join(parts)


SERVE_PAGE = """<!doctype html><html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>tf_audit</title><style>""" + HTML_STYLE + """
.grid{display:grid;grid-template-columns:minmax(240px,320px) 1fr;gap:16px;align-items:start}
@media (max-width:760px){.grid{grid-template-columns:1fr}}
.crumb{font-size:12px;color:var(--ink2);word-break:break-all;margin:0 0 8px}
.item{padding:5px 0;border-top:1px solid var(--grid);cursor:pointer;overflow:hidden;text-overflow:ellipsis;white-space:nowrap}
.item:first-child{border-top:0}.item.on{font-weight:600}
iframe{width:100%;height:80vh;border:1px solid var(--grid);border-radius:10px;background:var(--surface)}
.msg{color:var(--critical);font-size:13px}
</style></head><body><main><h1>tf_audit</h1><p class="sub">Click a folder to open it, then a dump (.json), view_frames file (.gv) to audit it. Runs only on this computer.</p>
<div class="grid"><div class="card"><div class="crumb" id="crumb"></div><div id="list"></div><p class="msg" id="msg"></p></div>
<iframe id="out" title="report" hidden></iframe></div></main>
<script>
const $=i=>document.getElementById(i);
function esc(t){return t.replace(/[&<>"]/g,c=>({"&":"&amp;","<":"&lt;",">":"&gt;",'"':"&quot;"}[c]))}
async function ls(p){const d=await (await fetch("/api/ls?path="+encodeURIComponent(p))).json();if(d.error){$("msg").textContent=d.error;return}
$("msg").textContent="";$("crumb").textContent=d.root+(d.path?"/"+d.path:"");let h="";
if(d.path)h+='<div class="item" data-d="'+esc(d.parent)+'">⬑ up</div>';
d.entries.forEach(e=>{const rel=(d.path?d.path+"/":"")+e.name;
h+=e.file?'<div class="item" data-f="'+esc(rel)+'">▣ '+esc(e.name)+'</div>':'<div class="item" data-d="'+esc(rel)+'">▸ '+esc(e.name)+'</div>'});
if(!d.entries.length)h+='<p class="sub">Nothing here.</p>';$("list").innerHTML=h}
$("list").addEventListener("click",async e=>{const t=e.target;if(t.dataset.d!==undefined)return ls(t.dataset.d);
if(t.dataset.f){$("msg").textContent="Auditing...";const r=await fetch("/api/audit",{method:"POST",headers:{"Content-Type":"application/json"},body:JSON.stringify({path:t.dataset.f})});
const d=await r.json();if(d.error){$("msg").textContent=d.error;return}$("msg").textContent="";$("out").hidden=false;$("out").srcdoc=d.html}});
ls("");
</script></body></html>"""


def make_server(root, port):
    """Local page: browse folders under root, click a dump or .gv file, see the report. Listens on 127.0.0.1 only,
    never leaves root, and rejects requests whose Host is not localhost."""
    import http.server
    import urllib.parse
    from pathlib import Path
    root = Path(root).resolve()

    def inside(rel):
        path = (root / rel).resolve()
        if path != root and root not in path.parents:
            raise ValueError("that path is outside the folder tf_audit was started in")
        return path

    class Handler(http.server.BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def reply(self, code, body, kind):
            data = body.encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", kind + "; charset=utf-8")
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(data)

        def local(self):
            if (self.headers.get("Host") or "").rsplit(":", 1)[0] not in ("127.0.0.1", "localhost"):
                self.reply(403, json.dumps({"error": "forbidden host"}), "application/json")
                return False
            return True

        def do_GET(self):
            if not self.local():
                return
            url = urllib.parse.urlparse(self.path)
            if url.path == "/":
                return self.reply(200, SERVE_PAGE, "text/html")
            if url.path != "/api/ls":
                return self.reply(404, json.dumps({"error": "not found"}), "application/json")
            try:
                rel = urllib.parse.parse_qs(url.query).get("path", [""])[0]
                folder = inside(rel)
                if not folder.is_dir():
                    raise ValueError("not a folder")
                entries = []
                for item in sorted(folder.iterdir(), key=lambda p: (not p.is_dir(), p.name.lower())):
                    if item.name.startswith("."):
                        continue
                    if item.is_dir():
                        entries.append({"name": item.name, "file": False})
                    elif item.suffix in (".json", ".gv"):
                        entries.append({"name": item.name, "file": True})
                parent = str(folder.parent.relative_to(root)) if folder != root else ""
                self.reply(200, json.dumps({"root": root.name, "path": "" if folder == root else str(folder.relative_to(root)),
                                            "parent": "" if parent == "." else parent, "entries": entries}), "application/json")
            except (ValueError, OSError) as exc:
                self.reply(200, json.dumps({"error": str(exc)}), "application/json")

        def do_POST(self):
            if not self.local() or self.path != "/api/audit" or "json" not in (self.headers.get("Content-Type") or ""):
                return self.reply(403, json.dumps({"error": "forbidden"}), "application/json")
            try:
                size = int(self.headers.get("Content-Length") or 0)
                if size > 10000:
                    raise ValueError("request too large")
                rel = json.loads(self.rfile.read(size) or b"{}")["path"]
                path = inside(rel)
                transforms, end_time = load_frames_gv(path) if path.suffix == ".gv" else load_dump(path)
                if not transforms:
                    raise ValueError("the file holds no transforms")
                found = audit(transforms, end_time)
                self.reply(200, json.dumps({"html": html_report(transforms, end_time, found, title=f"tf_audit: {rel}")}), "application/json")
            except (ValueError, OSError, KeyError) as exc:
                self.reply(200, json.dumps({"error": str(exc)}), "application/json")

    return http.server.ThreadingHTTPServer(("127.0.0.1", port), Handler), root


def serve(root, port, open_browser=True):
    import threading
    server, root = make_server(root, port)
    url = f"http://127.0.0.1:{server.server_address[1]}/"
    print(f"tf_audit is serving {root} at {url}  (Ctrl+C to stop)")
    if open_browser:
        threading.Timer(0.5, lambda: __import__("webbrowser").open(url)).start()
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass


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
               "  tf_audit.py --frames-gv frames_x.gv         audit a view_frames result\n"
               "  tf_audit.py --dump d.json --json            machine-readable, for CI\n"
               "exit status: 0 no problems, 1 problems found, 2 no usable input",
        formatter_class=argparse.RawDescriptionHelpFormatter)
    source = parser.add_mutually_exclusive_group()
    source.add_argument("--dump", help="audit a saved dump")
    source.add_argument("--live", action="store_true",
                        help="listen to /tf and /tf_static")
    source.add_argument("--frames-gv",
                        help="audit the .gv file written by `ros2 run tf2_tools view_frames`")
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
    parser.add_argument("--html", metavar="FILE", help="also write a self-contained HTML report (tree, charts, why and fix)")
    parser.add_argument("--serve", action="store_true",
                        help="open a page on this computer (127.0.0.1) to click-pick a dump or .gv under the current folder")
    parser.add_argument("--port", type=int, default=8765, help="port for --serve (default 8765)")
    parser.add_argument("--json", action="store_true", help="JSON report")
    args = parser.parse_args(argv)
    if args.serve:
        serve(".", args.port)
        return 0
    if not (args.dump or args.live or args.echo or args.frames_gv):
        parser.error("give one of --dump, --live, --frames-gv or --echo (or --serve)")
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
        elif args.frames_gv:
            transforms, end_time = load_frames_gv(args.frames_gv)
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
    if args.html:
        with open(args.html, "w", encoding="utf-8") as handle:
            handle.write(html_report(transforms, end_time, findings, args.max_age, args.min_rate))
        print(f"wrote {args.html}", file=sys.stderr)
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
