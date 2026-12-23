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
| `base_frame` | `--base` (default `base_link`) is missing, some frames are not connected to it, or the root above it is not `--root` |

`/tf_static` edges are never reported as stale, as time jumps or as future stamps.

Some nodes post-date transforms on purpose (Nav2's AMCL does, by `transform_tolerance`). Raise `--max-future` if yours is set above 1 s.

## Use

Try it on the included broken sample. This needs only Python 3, not ROS:

```bash
python3 tf_audit.py --dump samples/broken.json
```

```
duplicate_parent  'camera_link' has 2 parents: base_link, map
loop              loop through: sensor_a, sensor_b
stale             'base_link' -> 'imu' is 2.50 s old (limit 1 s)
time_jump         'odom' -> 'base_link' jumped back 1 time(s), worst -1.500 s; ahead 1 time(s), worst +2.000 s
base_frame        not connected to 'base_link': gripper, tool0
base_frame        not connected to 'base_link': sensor_a, sensor_b
10 frames, 22 transforms, 6 problem(s)
```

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
