# tf_audit

Finds problems in a ROS 2 TF tree, from a running system or from a saved dump.

| Check | Reported when |
|---|---|
| `stale` | a `/tf` edge's newest stamp is older than `--max-age` (default 1 s) at the end of the capture |
| `duplicate_parent` | a frame is given more than one parent |
| `static_conflict` | a frame is published on both `/tf` and `/tf_static` |
| `loop` | frames are ancestors of each other |
| `time_jump` | a stamp goes backwards, or advances more than `--max-jump` seconds beyond the time that passed between messages |
| `future_stamp` | a stamp is more than `--max-future` seconds (default 1 s) ahead of the clock when it arrives, which usually means unsynchronised machines |
| `low_rate` | with `--min-rate HZ` only: a `/tf` edge publishes slower than that, from message arrival times |
| `base_frame` | `--base` (default `base_link`) is missing, some frames are not connected to it, or the root above it is not `--root` |

`/tf_static` edges are never reported as stale, as time jumps or as future stamps.

Some nodes post-date transforms on purpose (Nav2's AMCL does, by `transform_tolerance`). Raise `--max-future` if yours is set above 1 s.

## Why this and not `view_frames`, `tf2_monitor` or `rqt_tf_tree`

Those show you the tree or one pair's timing and leave the judging to you. `tf_audit` checks the whole tree at once, says which frame is wrong and why it matters, works on a saved dump with no ROS, and exits non-zero so a CI job can fail on it. It does not draw the tree as a picture (`--tree` is text) and does not replace `tf2_echo` for reading a pose.

## Use

One file, Python 3 only, no ROS needed for saved dumps. Install it as a command, or just run the script.

```bash
pip install git+https://github.com/darshmenon/tf_audit      # gives you the `tf_audit` command (add `[echo]` for --echo)
tf_audit --help
```

One command to get the repo and run the script on a broken sample:

```bash
git clone https://github.com/darshmenon/tf_audit && python3 tf_audit/tf_audit.py --dump tf_audit/samples/broken.json
```

```
duplicate_parent  'camera_link' has 2 parents: base_link, map
                    why: a frame with two parents is not a tree; tf2 jumps between them and the robot pose flickers
                    fix: find the two nodes publishing it (`ros2 topic echo /tf`) and stop one, or rename a frame
loop              loop through: sensor_a, sensor_b
                    why: tf2 cannot look up a transform through a loop, so everything using these frames fails
                    fix: remove or reverse one of the listed edges
stale             'base_link' -> 'imu' is 2.50 s old (limit 1 s)
                    why: a transform that stopped updating makes tf2 extrapolate or fail, and nodes report 'transform not available'
                    fix: check that the publisher is running (a crashed driver or localisation node is the usual cause)
time_jump         'odom' -> 'base_link' jumped back 1 time(s), worst -1.500 s; ahead 1 time(s), worst +2.000 s
                    why: stamps that go backwards or leap forward make tf2 clear its buffer and drop lookups
                    fix: check for a restarting node, mixed sim and wall clocks, or machines with unsynchronised clocks
base_frame        not connected to 'base_link': gripper, tool0
                    why: frames not connected to the base frame cannot be transformed into it, so sensors there are unusable
                    fix: publish the missing link (a static_transform_publisher or the robot_state_publisher), or pass --base/--ignore
base_frame        not connected to 'base_link': sensor_a, sensor_b
10 frames, 22 transforms, 6 problem(s)
```

`--tree` prints the frame hierarchy first (`(static)` is a `/tf_static` edge, `(loop)` marks a frame already shown), and `--min-rate 5` also reports edges slower than 5 Hz. Real output on the same sample:

```
$ python3 tf_audit.py --dump samples/broken.json --tree
map
  camera_link (static)
  odom
    base_link
      camera_link (loop)
      imu
      laser (static)
tool0
  gripper (static)
...
```

`--html report.html` also writes one self-contained page (light and dark, no scripts): the frame tree with problem frames marked, edge age against `--max-age`, publish rate against `--min-rate`, each finding with why and fix, and a table of every check. Status is always a mark and a word, never colour alone. `tf_audit --serve` opens a page on this computer only (127.0.0.1, confined to the folder you start it in) where you click a `.json` dump or `.gv` file to audit it.

On a running system, with your ROS 2 setup sourced:

```bash
python3 tf_audit.py --live --duration 5 --root map --save tf_dump.json
```

Add `--use-sim-time` when the system runs on `/clock`, and `--tf-topic` or `--static-topic` for namespaced topics. `--json` prints a machine-readable report.

Exit status is 0 when nothing is found, 1 when there are problems, and 2 when there is no usable input.

A live capture only sees what is published while it listens. Set `--duration` longer than `--max-age`, or a publisher that stopped before the capture began will not be noticed.

Use `--ignore PATTERN` (repeatable, `*` and `?` allowed) for frames that are expected to be stale or unconnected, such as `--ignore 'wheel_*'`. Duplicate parents, static conflicts and loops are still reported.

## From `ros2 topic echo`

If you only have echoed messages, audit those. This needs PyYAML:

```bash
PYTHONUNBUFFERED=1 timeout -s INT 5 ros2 topic echo --full-length /tf > tf.txt
PYTHONUNBUFFERED=1 timeout -s INT 5 ros2 topic echo --full-length --qos-durability transient_local --qos-reliability reliable /tf_static > tf_static.txt
python3 tf_audit.py --echo tf.txt --echo-static tf_static.txt
```

Echo output carries no arrival times, so forward time jumps and future stamps cannot be detected, and `stale` is measured against the newest stamp in the file.

## Dump format

```json
{"end_time": 103.0,
 "transforms": [
   {"parent": "odom", "child": "base_link",
    "stamp": 100.0, "received": 100.0, "static": false}
 ]}
```

Times are in seconds. Translation and rotation are not stored, because no check uses them.

## Tests

```bash
python3 -m unittest discover -s tests
```

Tested with Python 3.10; the live mode with ROS 2 Humble.

## Credits

Inspired by the [tf2](https://github.com/ros2/geometry2) tools, in particular `view_frames`, `tf2_monitor` and `tf2_echo`.
