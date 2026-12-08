# Design

Decisions continue the numbering of `port-loop-closure-to-rust` (D7-D13 there).

## D14. A stream socket between the rig and the VIO

The capture node and the IMU node live in ROS 2 Foxy containers on the board; the VIO is a
host binary, because the GPU lane needs the host's Vulkan driver and the core needs a current
Rust toolchain that the container's Ubuntu does not have. Four ways to join them were open:

- **DDS.** The rig already publishes images. BEV_Jetson measured the trip: 6.1 Hz of 30
  arrived at a recorder on the same board. A Rust DDS client would be a second stack to keep
  in step with Foxy for a result that is already known.
- **The VIO as a library inside the capture node** (a C ABI over the crate). One process and
  no copy, but the node would link wgpu and a Rust runtime into a Foxy container, a VIO panic
  would take the cameras down with it, and the VIO could not be restarted or replaced while
  the cameras run.
- **Shared memory.** Saves one copy of 1.6 MB per set at 20 Hz - 32 MB/s, which the fed tests
  put at 4.6 % of a core for the sender - and costs a second protocol for lifetime and
  wake-up.
- **A stream socket.** One `write` per message, the kernel does the queueing, both sides
  already have it, and it crosses the container boundary with `network_mode: host` as it is.

The socket it is: TCP on loopback by default, a Unix socket by name where preferred. The
format (`docs/live-link.md`) is a 32-byte header and a payload; it carries a version and
refuses another one, and a receiver skips a kind it does not know.

## D15. The producer halves, the consumer assembles

The VIO runs on frames at half size. Halving in the capture node, where the frame is already
mapped, sends a quarter of the bytes (396 kB a frame instead of 1.58 MB) and costs one pass
with NEON. The halving is `(a+b+c+d+2)>>2`, the replay's; `link_tool selftest` holds the NEON
path to the scalar one and `slamrs-lc halve` + replay holds the scalar one to the replay
(same md5).

Frames travel one camera at a time and are grouped by the VIO, with the replay's rule: one
frame per camera, all within 1 ms, stamp = the integer mean. The capture node has no notion of
a set - its four consumer threads run independently - and giving it one would put a wait in
the capture path. A set that never completes is dropped when a newer one does and counted as
incomplete.

## D16. The replay's calls in the replay's order; parity is the acceptance test

`live` shares the replay's code for everything between the wire and `Vio::track`: the IMU lag
(3 731 525 ns), the rest correction, the dropping of non-advancing samples, the rule that
every sample up to 20 ms past a set is pushed before the set is tracked, and the CSV row.
What it adds is the order of arrival, and the design keeps that out of the result: a set is
tracked only when the IMU covers it, whatever came first.

That makes one test decisive, the port's test again: a log fed without loss
(`feed --lossless` into `live --policy all`) must give the replay's rows with status 1 to the
byte. It does - on the reference and the fast profile, from the full-size and the halved log,
through the Rust feeder and the C++ sender, with the frames 5 ms late, on the laptop's CPU
lane and on the TX2's GPU lane against the TX2's own replay. At the log's own pace under
`--policy newest`, on a machine that keeps up, the bytes are the same again, also with the
IMU arriving 85 ms after the frames it covers.

The live output has tracked sets only. The replay also writes a row for a set it could not
track (status 0); `live` counts those instead.

## D17. Falling behind: the newest set the IMU covers

`--policy newest`. When the tracker is free it takes the newest set whose IMU samples have
arrived, and drops the older ones. Three alternatives were tried or considered:

- *Track everything* (`--policy all`): the delay grows without bound once the mean cost
  exceeds the period. Kept for the parity test and for logs.
- *Newest set, full stop*: with the IMU arriving later than the frames the newest set is
  never trackable, and a set that waits is replaced by the next one. The first version did
  this and counted every such set as "behind".
- *Oldest set only, wait for its IMU*: correct accounting, half the rate when the IMU lags.

So sets wait in a short queue (`--queue`, 4) for their samples, and the choice is made among
those the IMU covers. Each drop has one cause in the summary: `dropped_behind` (covered, but
a newer one was too), `dropped_imu_gap` (inside a step of the IMU stream of more than 20 ms -
the replay does not track these either), `dropped_no_imu` (no sample for `--imu-wait-ms`),
`incomplete_sets`, and `lost_at_senders` from the gaps in the senders' sequence numbers.

The queue starts where the sets are assembled: the reader thread keeps up to `--queue` of
them for the tracker, not the newest one alone. Keeping one there was the second
alternative again in a smaller place, and cost 37 trackable sets of 1583 on a tracker that
kept up, with the IMU 30 ms behind the frames. With the queue that run drops none and gives
the lossless run's bytes, and so does one with the IMU 85 ms behind - its poses are then
116 ms old (median) instead of 25.

## D18. The start: at rest, from two whole seconds, and not before the rig moves

**What the core does** (read in the pinned source, `estimator/mod.rs`): it takes its start
attitude from one accelerometer sample - the first at or after its first frameset - sets the
velocity to zero, and discards the IMU samples before that frameset.

**What goes wrong.** The four cameras barely overlap, so a rig that stands still gives the
first frameset no landmarks (0-2 from matches across cameras). The estimate then runs on the
IMU alone until it has drifted far enough to triangulate (`vio_min_triangulation_dist`,
5 cm), and gets its first landmarks from a baseline that does not exist. What follows
depends on the velocity it has by then and on how many landmarks the scene gives:

- On the bench (TX2, the rig's own cameras and IMU, the rig standing, 22 s a run), started as
  the replay starts, 5 of 6 runs ran away (5.7-86 m) and one stopped 0.30 m off.
- In the walk logs the rig lies still for 7-13 s before it is picked up. Replayed, the
  estimate is by then 0.27 m (run2), 0.26 m (run5) and 0.33 m (run6) from where it started,
  moving at 3-9 cm/s; run2 passes 0.65 m on the way. Only vio1 holds (0.013 m).

Two things were found that push the velocity. The start sample is off the rest direction by
its noise (median 0.03 m/s2 on the bench, 3.5 % of the samples over 0.10, the largest 0.29),
and the rig then seems to accelerate by as much. And on the TX2's GPU lane the first
frameset takes a second, because the kernels are compiled then: the second frameset tracked
is a second after the first, with nothing but the IMU in between. The sample alone does not
do it: with only the start sample altered by up to 0.30 m/s2, replays of a static log that
has two landmarks at its first set all held (0.004-0.037 m).

**What `live` does.**

1. *The rest is the two seconds before the first frameset*, not the first two seconds of the
   stream, and it is checked: more than 0.08 rad/s or 0.5 m/s2 of spread on an axis is a rig
   in motion, and nothing is tracked until a frameset follows two seconds without it. Fed
   from the middle of the run6 walk, 24 windows in a row are refused (0.15-0.89 rad/s) and
   the VIO starts when the walk ends.
2. *The start attitude is the mean of those two seconds*: the one sample the core reads is
   replaced by 9.80665 m/s2 along the rest's mean direction.
3. *Warm-up*: three synthetic framesets are tracked on a VIO of its own before `live` listens
   (TX2: 736-749, 16-20, 14-17 ms). The first real frameset then takes 30 ms instead of
   950-1060.
4. *The start waits for the motion* (`--start motion`, the default). While the rig lies still
   - at most 0.01 rad/s and 0.25 m/s2 of spread over two seconds - no frameset is tracked;
   the VIO starts on the last frameset before that ends. Lying, the rig reads 0.001-0.005
   rad/s (five bench logs, six walk logs); held still in a hand, 0.013 and more, so a rig in
   a hand is not waited for and starts at once. The accelerometer cannot tell the two apart
   (0.03-0.14 lying, 0.09 and more in a hand); its limit is there for a start without
   rotation.

**What that gives.** With 1-3 and no wait (`--start still`) the bench runs of the morning
held: 0.013-0.205 m after 22 s in 6 of 6, against the 5 runaways in 6 that alternated with
them. Of two more that morning one ran away (15 m in 33 s). In the afternoon they did not
hold. The room had lost its daylight - the frames' means were 17-23 of 255 where they had
been 44-53, on the camera that sees least the image was flat - and a run had 2-17 landmarks
at a time where the morning's had 27-52: eleven runs ended 0.11-6.5 m from their start,
four of them by more than a metre. Whether the one sample the core reads is levelled or
every sample of the first 20 ms made no difference there (four runs each, alternating:
0.11-1.3 m and 0.13-6.5 m). And in the walk logs the estimate still moves 0.09-0.26 m before
the pick-up. So the start is better and the standing rig is not solved: without depth,
nothing holds the position but the IMU and the few landmarks a dim scene gives.

With the wait, the VIO starts at the pick-up on the four logs that have one (5.6-13 s into
the log) and at once on the two recorded from a hand; the walks then close as they do with
the other starts (run6 0.32 m, against 0.31 and 0.34). On the bench it waits: five runs of
45-60 s, 848-1139 framesets arriving, none tracked, and the status line saying why.

**What stays the replay's.** `--start replay` is the replay's start: the correction from the
first two seconds of the stream, the one sample. Parity (D16) is tested with it.

**What this is not.** It is a choice of start, not an initialiser: starting in motion takes a
visual-inertial alignment the core does not have. And it ends at the first pose: a rig that
stops for long in the middle of a run has landmarks by then, which is a different case, and
it has not been measured live. Nor has the wait been tried by hand: on the rig it has only
been seen waiting, and it has only been seen starting on recorded walks.

## D19. A producer never waits, and both ends count

`slamrs_link::Sender` takes a frame or a sample, copies it into a bounded queue and returns;
a thread of its own (SCHED_OTHER, whatever the caller runs at) connects, sends and
reconnects. A full queue loses its oldest message. Every message a producer makes gets the
next sequence number whether it is sent or not, so the VIO sees a producer's losses as gaps
and reports them, and the producer reports its own count in its status line. The queue is
two sets deep for frames and two seconds deep for the IMU: a late frame is worth nothing, a
late sample still closes a gap.

Pose subscribers get the same treatment from the other side: a subscriber that does not read
loses poses, not the VIO its time.

## D20. What is not in this change

- **Loop closure on live data.** The backend runs inline in the replay; live it would have
  to move behind a channel (D13). The poses here are odometry.
- **A ROS publisher.** `slamrs_link::Subscriber` is what one would be built on.
- **Recovery.** A track that diverges stays diverged; there is no reset.
- **Clock checks.** Frames and samples must be stamped on one clock (the rig: CLOCK_MONOTONIC,
  both nodes). HELLO carries the clock's name; nothing compares them yet.
