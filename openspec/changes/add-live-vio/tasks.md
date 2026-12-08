# Tasks

Numbers are from 2026-12-08: the laptop (x86-64, CPU lane) and the rig's TX2 (aarch64, L4T
R32.7.6, GPU lane, fast profile). run6 is `imglog_run6_20260907_143036` (88 s, 1758 sets, a
40 m walk that ends where it started). Checksums are of the pose columns
(`cut -d, -f1-20 slamrs_vio.csv | md5sum`). The commands are in `docs/live-link.md`.

## 1. The link (D14, D15, D19)

- [x] 1.1 `link.rs`: the 32-byte header, the five kinds, endpoints `tcp:HOST:PORT`,
  `unix:/PATH`, `unix:@NAME`; a kind that is not known is skipped, another version refused.
  Unit tests: header round trip and refusals, messages through a byte stream, endpoints.
- [x] 1.2 `link/cpp/slamrs_link.hpp`, one C++14 header: a `Sender` whose calls never wait
  (a thread of its own connects, sends, reconnects; a full queue drops its oldest message and
  counts it in `seq`), a `Subscriber` for poses. `link_tool selftest` passes on the laptop
  and on the TX2, where it compares the NEON halving with the scalar one.
- [x] 1.3 The halving exists once per language and gives the same bytes: `slamrs-lc halve`
  of run6, replayed, is the replay of the full-size log (`47eb6773...`, 1758 rows).
- [x] 1.4 run6 through the C++ sender (`link_tool send`) into `live --policy all
  --start replay`: the replay's tracked rows, `5bfe194e...`, 1746 rows.

## 2. `live` (D16, D17)

- [x] 2.1 Framesets from single frames by the replay's rule; a set that lost a camera is
  dropped when the next one completes; frames that do not fit are refused (unit tests).
- [x] 2.2 Parity without a clock: `feed --lossless` into `live --policy all --start replay`
  with the reference profile gives `5bfe194e...` - every row the replay tracks. The 12 sets
  it does not track lie in run6's eight IMU holes and have status 0 in the replay too. With
  the IMU arriving 30 ms after the frames instead of before them: the same bytes.
- [x] 2.3 Parity in real time: `feed --rate 1` into `live --start replay` on the laptop gives
  the fast profile's replay, `ae990658...`; nothing dropped, a pose 25 ms (median) and
  54-55 ms (p95) after its set's last frame.
- [x] 2.4 The IMU later than the frames, in real time. With the motion start and the IMU 30 ms
  behind the frames (`feed --rate 1 --frame-delay-ms -30`) nothing is dropped and the bytes
  are the lossless run's (`e489e0b1...`); a pose is 62 ms old (median) instead of 26. With
  the replay's start and the IMU 85 ms behind: `ae990658...`, a pose 116 ms old. Before the
  reader thread kept a queue of sets (D17) the first of these dropped 37 sets of 1583.
- [x] 2.5 `--policy newest` on a machine that does not keep up. The laptop with the
  reference profile at the log's pace (track 32 ms median, 62-63 ms p95): 1706-1707 of 1758
  sets tracked, 39-40 counted as dropped behind, first-to-last 0.35-0.37 m. The TX2 is
  section 4.
- [x] 2.6 The summary tells the causes apart: `dropped_behind`, `dropped_imu_gap`,
  `dropped_no_imu`, `incomplete_sets`, `lost_at_senders`, `frames_refused`, `imu_refused`,
  `sets_during_rest`; the status line names what is missing. A run that never started says
  why, and its `live_summary.json` is still JSON.
- [x] 2.7 Poses to subscribers (`watch`, `link_tool watch`) while tracking: one per tracked
  set, the same values as the CSV.
- [x] 2.8 `scripts/check_live.sh <run6>`: the checks of `docs/live-link.md` in one run, each
  with a verdict, on a port of its own.

## 3. The start (D18)

- [x] 3.1 The core's start read in the pinned source: one accelerometer sample, zero
  velocity, the IMU before the first frameset discarded.
- [x] 3.2 What a standing rig does to it, on the walk logs, replayed: when the rig is picked
  up the estimate is 0.267 m (run2, 12.95 s after its first frameset; 0.651 m on the way),
  0.260 m (run5, 7.15 s), 0.334 m (run6, 8.75 s) and 0.013 m (vio1, 5.6 s) from its start.
- [x] 3.3 The same on the bench (TX2, the rig's own cameras and IMU, the rig standing, 22 s a
  run, first-to-last):

  | start | time of day | runs | first-to-last | landmarks, median of a run |
  |---|---|---|---|---|
  | the replay's, no warm-up | 11:25-11:37, alternating with the next row | 6 | 40.9, 17.0, 5.74, 0.303, 86.4, 20.4 m | 63-128 |
  | `still` with the warm-up (levelling the four samples of the first 20 ms) | the same | 6 | 0.134, 0.118, 0.013, 0.039, 0.205, 0.084 m | 27-52 |
  | `still` with the warm-up (levelling the one sample the core reads) | 14:57-14:59 | 3 | 3.969, 0.850, 0.428 m | 13-17 |
  | `still`, the one sample | 15:23-15:29, alternating with the next row | 4 | 0.109, 0.129, 1.327, 0.540 m | 6-7 |
  | `still`, the four samples | the same | 4 | 0.132, 6.522, 0.337, 1.087 m | 2-11 |

  The first landmarks come 1.8-10.5 s after the start, when the estimate has drifted 1-11 cm
  on the IMU alone (16 of 17 `still` runs had none at their first set). What happens then is
  not the start's doing any more: the morning's six runs stop there (0.00-0.03 m/s at their
  end); of the afternoon's eleven, two do and nine still move (0.04-0.66 m/s). What differs
  is the light: the frames' means were 53, 48, 44 and 24 of 255 (cam1-4) in a log of 10:54
  and 23, 19, 17 and 16 in one of 15:20, their mean horizontal gradient 0.84, 0.84, 0.86 and
  0.38 against 0.28, 0.18, 0.12 and 0.00. The levelling does not: the two kinds, alternating
  in the same light, ended alike. The light was not varied on purpose, so it is the measured
  difference between the two sessions, not a tested cause.
- [x] 3.4 The start sample does not reach the trajectory: a static log with that sample
  altered by 0.30 m/s2 gives, with `--start still`, the same bytes as the log as recorded
  (`d56f0ace...`); with `--start replay` the two differ (`498e5abf...`, `528cf237...`).
- [x] 3.5 Warm-up: three synthetic framesets cost 736-749, 16-20, 14-17 ms on the TX2's GPU
  lane (21, 14, 12 ms on the laptop's CPU lane); the first real frameset then takes 30 ms
  instead of 950-1060 ms, and the second one tracked is the next one, not one a second
  later. Parity (2.2) holds with and without it.
- [x] 3.6 `--start motion`, the default. What tells a lying rig from a held one, over
  two-second windows: lying, the gyro spreads 0.0011-0.0047 rad/s (five bench logs, 8100
  windows; the lying phases of six walk logs) and the accelerometer 0.030-0.143 m/s2; held
  still in a hand the gyro spreads 0.0135 rad/s and more, the accelerometer 0.09 and more.
  Limits: 0.01 rad/s, 0.25 m/s2.
- [x] 3.7 The six walk logs under the three starts, fed without loss (fast profile, laptop),
  first-to-last:

  | log | `replay` | `still` | `motion` | `motion` starts |
  |---|---|---|---|---|
  | run1 | 0.244 m | 0.240 m | 0.240 m | at once: the rig is in a hand |
  | run2 | 7.360 m | 7.328 m | 7.334 m | 12.95 s in, at the pick-up |
  | run4 | 0.167 m | 0.159 m | 0.159 m | at once: in a hand |
  | run5 | 0.722 m | 0.457 m | 0.426 m | 7.15 s in |
  | run6 | 0.311 m | 0.336 m | 0.322 m | 8.75 s in |
  | vio1 | 0.471 m | 0.471 m | 0.478 m | 5.85 s in |

  The walks close alike: the motion start takes the creep before the pick-up out of the
  trajectory, not out of the closure. A change of three accelerometer samples at the start
  moved run6's closure from 0.287 to 0.336 m, so differences of that size between two
  starts say nothing. run2 fails under every start (7.3 m) for a reason that is not the
  start.
- [x] 3.8 The motion start in real time equals the motion start without a clock: run6,
  `e489e0b1...`, 1571 rows from the pick-up on. The same for the still start:
  `71c1aedb...`, 1746 rows.
- [x] 3.9 A rig that is moving does not start the VIO: fed from the middle of the run6
  walk, 24 frameset windows are refused (0.15-0.89 rad/s) and the VIO starts when the walk
  ends, on a rig at rest in a hand.
- [x] 3.10 On the bench the motion start waits: the rig standing, five runs of 45-60 s.
  848-1139 framesets arrive, none is tracked, the status line reads "the rig lies still: the
  VIO starts when it moves", and the run ends with "the VIO did not start: the rig lay still
  to the end". Nobody moved the rig, so the start itself has not been seen on it (5.6).

## 4. On the TX2, fed from run6 (GPU lane, fast profile)

- [x] 4.1 Parity: the TX2's replay of run6 (`522fca4a...`, 1746 rows) is what `feed
  --lossless` into `live --policy all --start replay` gives there.
- [x] 4.2 At the rig's 20 fps (`feed --rate 1`, `--policy newest`):

  | start | runs | tracked | dropped behind | track, median / p95 | pose age, median / p95 | first-to-last |
  |---|---|---|---|---|---|---|
  | motion | 3 | 1351-1360 of 1583 (85.3-85.9 %, 17.1-17.2 Hz) | 211-220 | 38.5-39.9 / 134 ms | 44.5-45.3 / 134-137 ms | 0.278, 0.335, 0.368 m |
  | still | 2 | 1516-1517 of 1758 (86.2-86.3 %, 17.2-17.3 Hz) | 229-233 | 38.4-38.5 / 128-130 ms | 42.9-43.1 / 129-131 ms | 0.341, 0.395 m |
  | motion, the IMU 30 ms behind the frames | 1 | 1351 of 1583 (85.3 %, 17.1 Hz) | 220 | 39.5 / 138 ms | 79.1 / 175 ms | 0.317 m |

  The median set fits the 50 ms period and the slow tail does not; that tail is what is
  dropped. A late IMU costs pose age, not sets.
- [x] 4.3 At 10 fps (`feed --rate 1 --every 2`): 778 of 792 sets (98.2 %, 9.8 Hz), 6-7
  dropped behind, track 40.7-40.9 ms median and 123 ms p95, first-to-last 0.263 m; two runs,
  the same bytes (`3f190a30...`).
- [x] 4.4 The motion start without a clock: 1571 of 1583 sets, first-to-last 0.323 m, the
  same bytes in three runs (`c837f53e...`).

## 5. On the rig (BEV_Jetson: `scripts/vio_rig.sh`, the capture and IMU nodes' `vio_link`)

- [x] 5.1 The rig's four cameras and its IMU into `live`, the rig standing on the bench:
  20.0 sets/s in, 200 IMU samples/s, nothing lost at the senders, no incomplete set, no IMU
  hole (the longest step between two samples 5.1-6.2 ms); the capture node's link queue
  never above 2 of 8 frames. With `--start still`, 98.9-100 % of the sets are tracked at
  19.8-20.0 Hz (17 runs), a pose 35 ms (median) after its set in the morning's light and
  27-28 ms in the afternoon's, when there was less to track.
- [x] 5.2 Tracked and recorded at once (`LOG=1`): 533 of 557 sets tracked (95.7 %), track
  37.0 ms median, 74.0 ms p95, while the same frames went to the eMMC; the log's first set is
  the live VIO's first set. A second, short one in the afternoon: 115 of 115.
- [x] 5.3 A VIO that is absent, comes, goes and comes back: the producers alone keep their
  20 sets/s and 200 samples/s for 25 s and count what they drop (the capture node's queue
  full at 8 of 8); they connect when `live` starts, notice when it stops, and reconnect to
  the next one, which tracks 669 of 669 sets.
- [x] 5.4 The IMU node's CSV writing moved off its sample loop. Under `log_rig.sh` (85 s of
  IMU around 40 s of image logging), the node before against the node after, alternating:
  7 and 3 steps of more than 20 ms (the longest 102.8 ms) before, 0 and 0 after (the longest
  step between two samples 9.0 ms).
- [x] 5.5 The capture node holds its frames back from the link for the 500 ms in which the
  cameras are still starting, as it does for the image log: its log reads "all 4 cameras
  streaming - frames go to the VIO in 500 ms (warmup)"; of the first 79 sets it counted, 67
  went to the link, and the VIO counted no incomplete set in any run.
- [ ] 5.6 A walk with the live VIO. Not done: the rig stood on the bench for all of this,
  and nobody carried it. Until then the live VIO is verified on recorded walks (sections
  2-4) and on a standing rig (this section), not on a rig that moves while it runs.

## 6. Not in this change (D20)

- A rig that stops for long in the middle of a run. It has landmarks by then, which is not
  the start's case; not measured live.
- Loop closure on live data, a ROS publisher for the poses, recovery from a diverged track.
