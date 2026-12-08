# The live link

`slamrs-lc live` runs the VIO on camera frames and IMU samples as they arrive. They reach it
over a stream socket, and its poses leave the same way. No ROS, no shared memory: the VIO is a
host binary (it needs the host's Vulkan driver), the rig's nodes run in containers, and a
socket is the one thing both sides have.

```
capture node ──frames──┐
                       ├──► slamrs-lc live ──poses──► subscribers (watch, a bridge, ...)
IMU node ─────samples──┘         │
                                 └─► slamrs_vio.csv, live_sets.csv, live_summary.json
```

## Run it

```bash
B=rust/target/release/slamrs-lc
$B live --gpu --out out/live1            # the VIO; waits for sources, Ctrl-C to stop
$B watch                                 # the poses of a running live, as CSV
$B feed <imglog dir> --rate 1            # a recorded log in the rig's place, at its own pace
$B feed <imglog dir> --lossless          # ... or as fast as live takes it (live --policy all --start replay)
$B halve <imglog dir> <out dir>          # a log at the VIO's resolution: a quarter of the bytes
```

On the rig the sources are BEV_Jetson's capture and IMU nodes, started with their `vio_link`
parameter. `feed` exists so that everything else can be tested without the rig.

## Wire format, version 1

One connection per peer. `live` listens on `--listen` (default `tcp:127.0.0.1:47800`; also
`unix:/path` and, on Linux, `unix:@name` for an abstract socket). Every message is a 32-byte
header and a payload, little-endian:

| offset | type | field | |
|---|---|---|---|
| 0 | u32 | magic | `SRLK` |
| 4 | u16 | version | 1 |
| 6 | u16 | kind | 1 HELLO, 2 IMU, 3 FRAME, 4 POSE, 5 END |
| 8 | u32 | len | payload bytes |
| 12 | u32 | aux | FRAME: camera index \| scale << 16; otherwise 0 |
| 16 | i64 | t_ns | the sample's or frame's own stamp |
| 24 | u64 | seq | counts every message the sender produced, sent or dropped |

| kind | payload |
|---|---|
| HELLO | text: `role=source name=<who> clock=<which>` or `role=subscriber name=<who>`. First message of every connection. |
| IMU | 6 x f64: accelerometer x y z in m/s2, gyro x y z in rad/s, in the sensor's frame. `t_ns` is the stamp as the node made it; `live` subtracts the calibrated lag. |
| FRAME | u32 width, u32 height, then `width * height` bytes of mono8. One camera's frame, already at the VIO's resolution (scale 2). `t_ns` is the exposure midpoint. |
| POSE | u32 status (1 = tracking), u32 skipped, 7 x f64 world-from-rig `tx ty tz qx qy qz qw` (the rig is the IMU frame), 3 x f64 velocity, 3 x f64 accelerometer bias, 3 x f64 gyro bias, u32 observations, u32 landmarks, f32 track_ms, f32 age_ms. Sent by `live` to subscribers, one per tracked set. |
| END | nothing. A log player's last message; a rig never sends it. |

A sender that cannot keep up drops its oldest queued message and still counts it in `seq`,
so the receiver sees the gap. A kind the receiver does not know is skipped. Another version
is refused.

## What `live` does with it

It makes the replay's calls in the replay's order, so the same inputs give the same poses:

- **Sets.** One frame per camera, all within 1 ms, stamped with the integer mean of their
  stamps. A set that never gets all its cameras is dropped when a newer one completes.
- **IMU before frames.** Every sample up to 20 ms past a set is pushed before the set is
  tracked. A set with no sample in those 20 ms is in a hole of the IMU stream and is not
  tracked, in the replay as here.
- **Policy.** `newest` (default): when the tracker is free it takes the newest set the IMU
  already covers; older ones are dropped and counted. `all`: every set in order, and a sender
  that outruns the tracker is held back.

Arrival order does not reach the trajectory: only which sets are tracked does.

### The start

A replay starts where its log starts. A live VIO has to choose the frameset it starts on,
and this one has a weak spot there. The four cameras barely overlap, so depth comes from
motion, and a rig that stands still gives the first frameset no landmarks. The estimate then
runs on the IMU alone until it has drifted the 5 cm it takes to triangulate - from a baseline
that is not there. On the walk logs the estimate had moved 0.09-0.33 m by the time the rig
was picked up; on the bench the replay's start ran away in 5 of 6 starts.

So `live` chooses (`--start motion`, the default):

- **Not before the rig moves.** While the rig lies still - no more than 0.01 rad/s and
  0.25 m/s2 of spread on an axis over two seconds (`--move-gyro-std`, `--move-accel-std`) -
  nothing is tracked, and the status line says so. The VIO starts on the last frameset
  before the rig moves. A rig held still in a hand does not lie still (0.013 rad/s and
  more), and starts at once.
- **Two seconds at rest before it.** The gyro bias and the accelerometer's excess along
  gravity are measured over the two seconds before the first frameset. With more than
  0.08 rad/s or 0.5 m/s2 of spread in them (`--rest-gyro-std`, `--rest-accel-std`) the rig
  is moving, and the VIO does not start: it says so and waits.
- **The start attitude is their mean.** The core takes its start attitude from one
  accelerometer sample, the first at or after its first frameset. One sample is off the rest
  direction by its noise - 0.03 m/s2 typical on this rig, up to 0.3 on the bench - and the
  VIO then starts with a rig that seems to accelerate by as much. `live` gives the core the
  mean of the two seconds in that sample's place.
- **Warm-up.** Before it listens, `live` tracks three synthetic framesets on a VIO of its
  own. On the TX2's GPU lane the first frameset otherwise takes about a second (the kernels
  are compiled then), and the second one tracked is a second later (`--no-warmup`).

`--start still` does not wait for the motion: it starts on the first frameset that follows
two seconds at rest. A rig left standing is then held by the few landmarks its cameras find,
and that depends on the light. On the bench in the morning its position crept 0.01-0.2 m in
22 s, with 27-52 landmarks at a time. In the afternoon, the frames less than half as bright,
it had 2-17 landmarks and ended 0.1-6.5 m off, four runs of eleven by more than a metre. It
is for a bench check of the plumbing and for a rig that is about to be moved; a rig that
stands should be left to the default.

`--start replay` is the replay's start: the correction from the first two seconds of the IMU
stream, the start attitude from the one sample. With it, `--policy all` and
`feed --lossless`, `live` is the replay to the byte.

There is no start from a rig in motion: that takes a visual-inertial alignment the core does
not have. And nothing here looks after a rig that stops for long in the middle of a run.

## What it writes

With `--out DIR`: `slamrs_vio.csv` (the replay's columns, tracked sets only), `live_sets.csv`
(`t_ns, wait_ms, track_ms, age_ms, skipped, keyframe`), `live_summary.json`. Every `--status-s`
seconds one line:

```
live   45.0 s  sets 20.0/s  tracked 19.7/s  dropped 0.3/s  imu 198/s  track 31 ms  age 32 / 65 ms  pos [-2.114 -8.002 1.719]
```

`age` is from the arrival of a set's last frame to its pose, median and p95. In place of the
position the line says what is missing: no source, no IMU samples, no camera frames, the
rest still being measured, or a rig that lies still and has not moved yet. A run that ends
before the VIO has started says so in its last line, and why.

| in the summary | means | look at |
|---|---|---|
| `sets_during_rest` | sets that came before the VIO started | what the status line said then: the rig lay still (the VIO waits for it to move) or was moving (it waits for two seconds at rest) |
| `dropped_behind` | the tracker was busy and a newer set took this one's place | a lower camera rate, the fast profile, the GPU lane |
| `dropped_imu_gap`, `imu_holes`, `imu_max_step_ms` | the IMU stream has steps of more than 20 ms | the IMU node: what stalls its sample loop |
| `dropped_no_imu` | no IMU sample came for `--imu-wait-ms` | whether the IMU node runs and is connected |
| `incomplete_sets` | a camera's frame never arrived | the capture node's own drop counters |
| `lost_at_senders` | gaps in the senders' sequence numbers | a sender's queue overflowed: `live` reads too slowly or was away |
| `frames_refused`, `imu_refused` | stamps going backwards, sizes that do not fit | two sources of one kind, or a clock that jumped |

## The C++ side

[link/cpp/slamrs_link.hpp](../link/cpp/slamrs_link.hpp) is the whole rig side: one header,
POSIX only.

```cpp
slamrs_link::Options o;
o.endpoint = "tcp:127.0.0.1:47800";
o.name = "argus_capture";
o.max_queue = 8;                                   // two sets: stale frames are worth nothing
slamrs_link::Sender link(o);
link.frame_halved(cam, t_ns, y_plane, pitch, width, height);   // halves exactly as the replay does
link.imu(t_ns, acc, gyr);
```

Neither call waits on the socket. A thread owned by the `Sender` connects, sends, and
reconnects when `live` restarts. `slamrs_link::Subscriber` reads poses.

`link/cpp/link_tool` checks it without a rig (`make -C link/cpp test`):

| | |
|---|---|
| `link_tool selftest` | header bytes, halving (NEON against scalar), queueing, drops, reconnect, pose decoding |
| `link_tool send <imglog dir>` | a full-size log through the C++ sender, nothing dropped |
| `link_tool watch` | poses, printed as `slamrs-lc watch` prints them |

## Checks

Each of these must hold after any change to the link or to `live`. `<run6>` is
`imglog_run6_20260907_143036`; the checksums are of the pose columns
(`cut -d, -f1-20 slamrs_vio.csv | md5sum`), reference profile, CPU lane.
`scripts/check_live.sh <run6>` runs them all, in about 17 minutes, and says which hold.

| check | expected |
|---|---|
| `replay <run6> out --no-lc` | `47eb6773ce207304fc14a0df11e9acff`, 1758 rows |
| the same, rows with status 1 only | `5bfe194eb53491972e9fdd5c7b0ce56d`, 1746 rows |
| `live --once --policy all --start replay --config config/slamrs/bev_vio_config.json` + `feed <run6> --lossless` | `5bfe194e...` |
| the same with the IMU later than the frames (`feed --lossless --frame-delay-ms -30`) | `5bfe194e...` |
| the same fed by `link_tool send <run6>` instead of `feed` | `5bfe194e...` |
| `halve <run6> half`, then `replay half out --no-lc` | `47eb6773...` |
| `live --once --start replay` + `feed <run6> --rate 1` on a machine that keeps up (fast profile) | the fast profile's replay: `ae99065883ab66df2b8f0d70babb2a8a` |
| `live --once --start still` + `feed <run6> --rate 1`, and `live --once --policy all --start still` + `feed <run6> --lossless` | each other: `71c1aedbb2cf274f84b09ef68eba1a0b`, 1746 rows |
| `live --once` + `feed <run6> --rate 1` (the motion start), and `live --once --policy all` + `feed <run6> --lossless` | each other: `e489e0b17b063ad14a75a405e06b75db`, 1571 rows from 8.75 s into the log, where the rig is picked up |
| the IMU later than the frames at the log's pace: `live --once` + `feed <run6> --rate 1 --frame-delay-ms -30`, and `live --once --start replay` + `feed <run6> --rate 1 --frame-delay-ms -85` | nothing dropped behind: `e489e0b1...` and `ae990658...` |

The 12 sets that are never tracked on run6 lie in its IMU holes: `imu0.csv` has 8 steps of
80-109 ms, 5 s apart.

The checks at the log's pace need a machine that keeps up and is left alone: a build running
beside one cost it 88 sets. When one of them fails, the script prints how many sets were
dropped behind: bytes that differ with nothing dropped are the real failure.
