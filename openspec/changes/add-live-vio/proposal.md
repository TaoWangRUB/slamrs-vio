# Proposal

## Why

Everything this repository has shown so far, it has shown on a log read back from disk. The
replay tracks every frameset of run6 deterministically, ends the 88 s walk 0.31-0.33 m from
its start, and on the TX2 its GPU lane costs 48-52 ms per set. None of that runs while the
rig moves. The feasibility check of 2026-12-07 (`docs/measurements.md`) named it as the
missing piece: both engines take the IMU on the TX2 as replays, neither is wired to the
cameras, and of the two slam-rs was the more accurate (0.23-0.31 m at the end of run6
against cuVSLAM's 1-2 m with its IMU).

The decision of 2026-12-08 is to pursue slam-rs, in this repository of its own, live.

A live VIO needs four things the replay never had to have:

- **A way in.** The capture node and the IMU node run in ROS 2 Foxy containers; the VIO is a
  host binary, because its GPU lane needs the host's Vulkan driver. BEV_Jetson measured what
  DDS does to four cameras of images on this board: 6.1 Hz of 30 reached a recorder on the
  same machine.
- **A rule for falling behind.** A replay has no clock. Live, the fast profile's median set
  fits the 50 ms frame period on the TX2 and its slow tail does not.
- **A start.** The replay takes the gyro bias and gravity from the first two seconds of the
  file, which the operator kept still. A live stream has no first two seconds that anyone
  promised - and a start on a rig that stands still turned out to be this VIO's weak spot.
- **Accounting.** A replay that tracks every set needs no drop counters. A live run that
  cannot say what it dropped, and why, cannot be compared with anything.

## What Changes

- **`slamrs-lc live`**: the VIO on frames and IMU samples as they arrive over a stream socket,
  a pose out for every tracked frameset - to subscribers on the same socket and to
  `slamrs_vio.csv` in the replay's format. It makes the replay's calls in the replay's order.
  `--policy newest` tracks the newest frameset the IMU covers and counts what it drops by
  cause; `--policy all` tracks everything and holds the sender back.
- **The start**: `live` starts from a rig at rest - two checked seconds before its first
  frameset, their mean as the start attitude, the GPU kernels compiled beforehand - and by
  default not before the rig moves: a rig left standing gives this VIO no depth, and its
  estimate creeps or runs away.
- **The link**: wire format version 1 (`rust/slamrs-lc/src/link.rs`, `docs/live-link.md`) - a
  32-byte header and a payload, kinds HELLO, IMU, FRAME, POSE, END. Single-camera frames,
  halved by the producer; framesets are assembled by the VIO.
- **`slamrs-lc feed`**, a recorded log played into `live` in the rig's place, at the rig's
  pace or without a clock; **`halve`**, a log at the VIO's resolution; **`watch`**, the poses
  of a running `live`.
- **`link/cpp/slamrs_link.hpp`**: the rig's side in one C++14 header - a sender that never
  blocks its caller, and a pose subscriber - with `link_tool` to check it without a rig.
- **In BEV_Jetson** (the rig's repository): a `vio_link` parameter on the capture node and on
  the IMU node, `scripts/vio_rig.sh` to run a live session, and the IMU node's CSV writing
  moved off its sample loop (it cost every walk log 7-10 holes of ~100 ms).
- **Parity as the acceptance test**, as for the port: a log fed without loss must give the
  replay's poses to the byte, through the Rust feeder and through the C++ sender.

## Capabilities

- `live-vio`: ADDED - the VIO on live data, reproducing the replay, with bounded latency and
  accounted drops.

## Impact

- New: `rust/slamrs-lc/src/{link,live,feed}.rs`, `link/cpp/`, `docs/live-link.md`,
  `scripts/deploy_tx2.sh`.
- Changed: `log.rs`, `vio.rs`, `main.rs` share what the replay and `live` both use (the rest
  correction, the halving, the CSV row). The replay's output is unchanged to the byte.
- BEV_Jetson: `ros2/bev_camera` (the header, the capture node), `ros2/bev_imu`,
  `docker-compose.yml`, `scripts/`.
- Not in this change: loop closure on live data (the backend stays inline in the replay), a
  ROS publisher for the poses, a re-pin of the slam-rs core, recovery from a diverged track.
