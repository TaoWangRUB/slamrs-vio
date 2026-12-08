# Measurements and method notes

Everything measured with slam-rs on the BEV rig's logs up to the split from
[BEV_Jetson](https://github.com/TaoWangRUB/BEV_Jetson) on 2026-12-08, carried over unchanged from
that repo's `scripts/README.md`. Read it with three things in mind:

- **Rig-side paths are BEV_Jetson's.** `scripts/vo/…`, `replay_host.sh`, `replay_raw.sh`,
  `log_rig.sh`, "README section 6" and the cuVSLAM bags are in the rig repo. `datasets/…` is
  wherever the logs are kept; they were recorded into `BEV/datasets/`.
- **Commit hashes are BEV_Jetson's** (`9843732`, `75dac4a`, …). The same commits are in this
  repo's history under new hashes, with the same dates and subjects.
- **"Host" or "Dell" is the x86 laptop** (RTX A2000), "Mac" an Apple M5 Pro, "TX2" the rig's
  Jetson TX2 (L4T 32.7.6).

Newer results are in the [README](../README.md) and in `openspec/changes/`.

## On the TX2 against cuVSLAM with the IMU (2026-12-07)

The question was whether the rig can run a VIO on the TX2 itself. Both engines did, as replays
of run6 (88 s, about 40 m, ends where it starts), MAXN with the clocks pinned. Nothing was live:
the rates at a camera feed are computed from the measured cost of every set, with the rule the
live node uses (when the tracker is free it takes the newest set and drops the ones in between).

| on the TX2, whole walk | tracker per set, median / mean / p95 | at a 20 fps feed | ends this far from its start |
|---|---|---|---|
| slam-rs VIO, GPU lane, fast profile, every set | 38 / 52 / 154 ms | 69-80 % of the sets, 13.8-16.1 Hz | 0.310 m (laptop 0.311) |
| the same on every second set (10 fps) | 39 / 48 / 112 ms | 98-99 % of a 10 fps feed | 0.229 m (laptop 0.228) |
| the same on the sets a 20 fps feed would deliver (1399 of 1758) | | 15.9 Hz | 0.219 m |
| cuVSLAM, cameras only, precision (the live node today) | 42 / 49 / 87 ms | 14.6 Hz (the real node: 14.5 Hz) | 3.19 m (laptop) |
| cuVSLAM + IMU, upstream fix #192, background BA on the CPU | 67 / 73 / 104 ms | about 11 Hz | 1.65 m |
| cuVSLAM + IMU, upstream fix #192, inline BA on the GPU | 137 / 142 / 283 ms | about 7 Hz | 1.79 m |

- slam-rs on the TX2 equals the laptop's trajectory to 1 mm RMS and stays within 0.07-0.13 m
  median (0.24-0.37 m max) of the laptop's reference-profile run. Pose age at a 10 fps feed:
  39-61 ms median, 135-159 ms p95. The cost follows the walk: 37, 43, 55, 70, 81, 59, 42, 42,
  32 ms mean per 10 s. Peak memory about 2.1 GB.
- cuVSLAM's library as installed on the board is not usable with the IMU: with bundle adjustment
  inline the pose ran away at the camera rate in 3 of 3 runs, in the background it aborted in
  1 of 12 (`std::out_of_range` in `run_imu_sba`). Upstream commit `498c165` (cuVSLAM #192) fixes
  both; the rows above are a scratch build with it.
- Not tested: live images, any log but run6. cuVSLAM with the IMU is not repeatable (about
  0.5 m between identical runs); slam-rs is.

## slam-rs (Rust Basalt sqrt VIO) on raw logs

[slam-rs](https://github.com/rerun-io/examples-monorepo/tree/main/packages/slam-rs) runs any
number of cameras **with** the IMU and needs no camera overlap, which cuVSLAM's multicam mode
cannot. These feed it a `log_rig.sh` directory directly through its PyO3 API — no RRD, no catalog.
Build the core once in a checkout (`cargo build --release -p slam-rs-py`, then copy
`target/release/lib_core.so` to `slam_rs/_core.so`) and point `SLAM_RS_DIR` at it.

**On the TX2** (`build_slamrs.sh` with `PYTHON=` a conda-forge 3.12 env; 11 min build) slam-rs
gives the host's result - same sets tracked, positions within 1-14 mm median - at ~5x the cost.
Measured 2026-09-28, MAXN, alongside cuVSLAM replaying 20 s clips of the same logs at 20 fps
(`replay_host.sh` runs on the board too; patch 0003 applied):

| per camera set, median | host | TX2 | TX2 at 20 fps |
|---|---|---|---|
| slam-rs VIO, 1 thread (full logs) | 35-45 ms | 184-223 ms | no: offline only, ~5 Hz |
| slam-rs VIO, 4-6 threads (run6, 500 sets) | - | 148-151 ms | no: ~6.7 Hz, the estimator is one thread |
| cuVSLAM VO precision, `Track()` | 6-8 ms | 54-73 ms (callback 82-100) | no: 46-58 % of sets kept |
| cuVSLAM VO performance, `Track()` | 3-4 ms | 24-44 ms (callback 51-69) | borderline: 72-91 % kept |
| slam-rs VIO, GPU lane (frontend on wgpu, clocks locked) | 21-27 ms | not measured | - |

The modular node's remap is ~26 ms of each TX2 callback; the fused node does it on the GPU.

**The GPU lane** (`GPU=1 build_slamrs.sh`, `run_slamrs.py --gpu`) moves the frontend - pyramid, FAST
detection, KLT, stereo - onto CubeCL kernels through wgpu/Vulkan; the estimator stays one CPU thread in
either lane, by upstream's design. Measured 2026-10-16 on the host's RTX A2000 against the CPU lane of
the same build on the same logs (`compare_lanes.py`); the CPU lane of the `gpu-wgpu` build is
byte-identical to the CPU-only build:

| run5 / run6, median per set | CPU lane | GPU lane, clocks locked | GPU lane, clocks managed |
|---|---|---|---|
| `track()` | 51 / 44 ms | **21 / 27 ms** | 33 / 41 ms |
| frontend | 36 / 24 ms | 5.0 / 4.8 ms | 17 / 20 ms |
| estimator (`measure`) | 8.7 / 14.0 ms | 10.2 / 15.6 ms | 11.9 / 17.5 ms |
| sets tracked | 1756 / 1746 | same | same |
| position vs the CPU lane, RMS after rigid alignment | - | 1.1 / 0.3 cm | 1.1 / 0.3 cm |

So the lane is valid - identical tracking, trajectories within a centimetre, which is upstream's own
bar (design notes D64 / D83: inside the accuracy band and faster than the CPU lane). Two things to
know before quoting its speed:

- **Lock the clocks.** The lane loads the GPU 10-20 %, so the driver drops the A2000 from 1357 to
  ~300 MHz a few seconds in and every round trip takes 4x longer: the frontend goes 5 -> 20 ms and
  stays there even when the window is nearly empty. `sudo nvidia-smi -lgc 1357,1357` and
  `sudo nvidia-smi -lmc 5501,5501` for the measurement, `-rgc` / `-rmc` after. On the TX2 that is
  what `jetson_clocks` does.
- **The estimator is the floor.** With the frontend at 5 ms, `measure` is 10-16 ms median and
  29-45 ms p95 at keyframes, and ~1.5 ms slower in the GPU lane (the wgpu worker thread competes for
  the core). Four CPU frontend threads buy nothing on the host (41.5 vs 43.9 ms). The TX2's 184-223 ms
  per set holds the same split, unmeasured: the GPU lane can only take the frontend's share, and
  upstream's post-pin work (landmark blocks and normal-equation assembly on the CPU pool, `bfd4e17`)
  is what addresses the rest.

Not run on the TX2 yet (board unreachable 2026-10-16): it needs a Vulkan ICD on L4T 32.7 and the
`gpu-wgpu` build there.

**Compare against the right cuVSLAM replay.** Any replay made before `75dac4a` (2026-09-08) is
missing camera 0's stereo partner, and its teleports are that bug, not the tracker: run6 goes
from 2 jumps to 0 with the fix, run5 from one 51.8 m/s jump to 0. Take VO from a VO-only replay
(`OBS=1 replay_host.sh <bag> 0.5`), and SLAM from a separate `SLAM=1 SLAM_PRIMARIES='[0,2,4,6]'`
replay passed as `--slam-bag`. A SLAM replay that overruns its per-set budget drops sets, and the
widened gaps make the VO itself jump - README section 6 has the configs that avoid it. Check the
node log says what you asked for ("SLAM ON: ... over 4 primary cameras", "odometry multicam_mode"):
a launch argument the installed `install_host/` does not declare is dropped silently.

| script | runs on | purpose |
|---|---|---|
| [scripts/slamrs/make_calib.py](../scripts/slamrs/make_calib.py) | dev | write [config/slamrs/bev_calib_s2.json](../config/slamrs/bev_calib_s2.json): KB4 fitted to the Mei intrinsics (slam-rs has no omni model; its KB4 uses `atan2` so it holds our >180° lenses), rig extrinsics, and the round-2 Kalibr `T_cam_imu` — whose only tracked copy is that JSON |
| [scripts/slamrs/fit_kb4.py](../scripts/slamrs/fit_kb4.py) | dev | the KB4 fit on its own: residual per camera out to 100° incidence |
| [scripts/slamrs/build_slamrs.sh](../scripts/slamrs/build_slamrs.sh) | dev / TX2 | build `slam_rs/_core.so` in the submodule without pixi; `GPU=1` adds the CubeCL/wgpu (Vulkan) frontend lane, `PYTHON=` a ≥3.12 interpreter on the TX2 |
| [scripts/slamrs/run_slamrs.py](../scripts/slamrs/run_slamrs.py) | dev | replay a raw log through `slam_rs.Vio` at half resolution; IMU stamps shifted by Δ from `imu_mpu9250.yaml`; writes one pose row per set with `track_ms` and its `fe_ms` / `est_ms` split. `--gpu` runs the frontend lane on the GPU (needs the `GPU=1` build); `--dry-run` checks everything but slam-rs |
| [scripts/slamrs/compare_lanes.py](../scripts/slamrs/compare_lanes.py) | dev | A/B two `run_slamrs.py` outputs of one log (CPU vs GPU lane, or two builds): sets tracked, position disagreement raw and rigid-aligned, path length, `track_ms` / `fe_ms` / `est_ms` medians and the speed ratio |
| [scripts/slamrs/plot_methods.py](../scripts/slamrs/plot_methods.py) | dev | the two methods as one 1920x1080 image: first-to-last for the odometry alone and with loop closure, and compute per frame set split into tracking and loop closure, per walk. Takes a `slamrs-lc replay` directory (its `replay.log` stage timers if present) and a `replay_raw.sh` SLAM directory per walk |
| [scripts/slamrs/compare.py](../scripts/slamrs/compare.py) | dev | score it against cuVSLAM's `obs_*` bag: continuity, path length, and a Sim(3) fit whose **scale** is an independent check on cuVSLAM's (IMU vs camera baselines) |
| [scripts/slamrs/handeye.py](../scripts/slamrs/handeye.py) | dev | cam1↔IMU rotation and time offset from the gyro vs cuVSLAM's rotation — a cross-check on Kalibr (rotation agrees to <1°; the offset is too coarse to use) |
| [scripts/slamrs/run_slamrs_lc.py](../scripts/slamrs/run_slamrs_lc.py) | dev | the same replay with the **loop-closing backend** beside the VIO: writes the pure-VIO csv plus `slamrs_lc.csv` (corrected frames), `keyframes_lc.csv`, `loop_edges.csv`, `hypotheses.csv` (every candidate and why it was rejected), `timings.csv`. `--keyframes-out` also exports each keyframe's frames, pose and landmarks |
| [scripts/slamrs/loop_closure/](../scripts/slamrs/loop_closure/) | dev | the backend: KB4 + rig (`camera.py`), keyframes from the VIO's snapshots (`keyframes.py`), ORB + landmark association + hash bag-of-words (`features.py`), spatial/appearance retrieval (`retrieval.py`), cuVSLAM's two-step PnP gates (`verify.py`), the 4-DoF pose graph (`posegraph.py`), `LoopClosureBackend.on_keyframe` (`backend.py`). Parameters in [config/slamrs/bev_lc_config.json](../config/slamrs/bev_lc_config.json); design in `openspec/changes/add-slamrs-loop-closure/design.md` |
| [scripts/slamrs/test_loop_closure.py](../scripts/slamrs/test_loop_closure.py) | dev | synthetic tests on the real KB4 + extrinsics: model round trip, HashBow, the verifier recovers an injected loop pose and rejects a look-alike, determinism, the graph removes injected drift, the time gate |

**Loop closure (`run_slamrs_lc.py`).** slam-rs is pure odometry — upstream states "mapper output is
not" supported — so the backend lives beside it in Python and never touches the VIO's output. It is
cuVSLAM's backend design on slam-rs's keyframes: retrieve earlier keyframes by pose radius (older
than `min_separation_s` only; the radius is the KLT tracker's reach, 1 m on this rig — beyond it no
candidate ever produced a track); project the candidate's landmarks — every landmark the keyframe
observed, held in its own rig frame — and its neighbours' into the current cameras with the pose
guess and track their stored appearance, the frontend's own observation at keyframe time, with
Lucas-Kanade from there, forward-backward checked and NCC-gated (cuVSLAM's correspondence step;
every hypothesis records how many landmarks survived each stage). ORB and the hash bag-of-words are
off by default (`features.orb_enabled`): they only serve appearance retrieval after drift beyond the
radius, and on these raw fisheyes ORB descriptors are near-random across keyframes (Hamming 80 vs
122 random). Then solve a multi-camera
PnP-RANSAC on the best pair, refine jointly, and accept only through cuVSLAM's gates (≥ 40 landmarks,
inlier ratio ≥ lerp(0.5 @ 40 → 0.3 @ 200), refined pose consistent with the first). An accepted edge
goes into a 4-DoF pose graph (position + yaw; roll and pitch stay the VIO's) with a Huber kernel and
is solved at once; edges whose residual exceeds 3σ afterwards are dropped and the graph re-solved.
Everything is seeded and synchronous, so the same log gives the same bytes — the property
cuVSLAM's replay lacks (README §6). `compare.py <bag> <vio csv> <lc dir>` scores it;
`rerun_compare.py --lc-dir` draws the closed path in purple with its edges.

**Measured on run5 and run6** — the only revisits these logs hold are the near ones, so this
verifies the pipeline, not the benefit (that needs the closed-circuit log of
`openspec/changes/add-slamrs-loop-closure` task 7). The first column is the 2026-10-18 design
(Mac and Dell agree on run6 to the inlier count; run5's VIO differs by 8 cm between the two
builds, so its edges differ), the second the 2026-10-19 review's changes: observed landmarks in
the keyframe records, ORB off, the radius set to the tracker's reach, the analytic Jacobian.

| run5 / run6 | 10-18 design | after the review | after 9.7, depth confidence (defaults now) |
|---|---|---|---|
| keyframes / hypotheses / accepted | 251 / 603 / 3, 243 / 574 / 3 | 251 / 266 / **20**, 243 / 242 / **29** | 251 / 236 / **28**, 243 / 189 / **47** |
| accepted across the 70 s end-of-log loop | 0 / 0 | 0 / 0 | **10 / 19** (ratios 0.62–0.89) |
| accepted from the opposite heading (> 120°) | 0 / 0 | 12 / 19 | 13 / 18 |
| hypotheses with no track at all | 349 / 377 | 11 / 28 | 15 / 28 |
| landmarks per keyframe, median (weak share) | ~45 / ~55 | 165 / 220 | 166 / 220 (7 % weak, not tracked) |
| first-to-last distance, VIO → closed | 0.51 → 0.17, 0.33 → 0.11 m | 0.51 → 0.16, 0.33 → 0.11 m | 0.53 → 0.14, 0.33 → 0.12 m |
| closed vs VIO position, median / max | 0.14 / 0.48, 0.17 / 0.45 m | 0.14 / 0.50, 0.18 / 0.48 m | 0.15 / 0.54, 0.24 / 0.50 m |
| VIO vs cuVSLAM, Sim(3) RMS (the noise floor) | 0.65 / 0.78 m | same | same |
| per keyframe: features / verify (median, kf with candidates) | 44 / 379 ms (204), 36 / 418 ms (194) | 1 / 1263 ms (115), 1 / 964 ms (118) | 0 / 508 ms, 0 / 345 ms (Mac, three replays in parallel) |
| verify, whole run | 75 / 70 s | 107 / 94 s | 53 / 38 s |
| per accepted closure: pose-graph solve | 2.8 / 3.0 s | 1.1 / 1.2 s | 0.47 / 0.40 s (Mac) |

The review's changes, in order of effect: the 2 s post-closure throttle copied from cuVSLAM had
skipped 50 / 47 of the 111 / 110 keyframes that had an older keyframe within 1 m, so it is off by
default and a travelled-path gate (`min_path_m`, 2 m between the two keyframes) filters the rig
closing against itself while standing still; keyframe records hold every landmark the keyframe
observed, not only the ones it hosts; the radius is the tracker's reach; ORB is off; the pose graph
has its analytic Jacobian. The opposite-heading edges are the corridor walked out and back: only a
median 43 tracks survive the forward-backward check there against 507 same-direction, because the
walls are seen foreshortened the other way round — cuVSLAM's patch tracker has the same limit.

**Depth confidence (task 9.7, design D2c)** is what closes the long loop. The only revisit 70 s
apart in these logs — the rig returning to its first metres at the end — solved to the same 0.30 m /
7° correction on every one of its 111 hypotheses and was rejected on all of them, because the
early keyframes were recorded while the rig stood still and their landmarks' depths were frozen at
marginalisation with no parallax behind them. The tracker now keeps a finalised keyframe's record
open: a landmark's position follows the latest snapshot while it is alive, its parallax and
observation count (from the frontend's keypoint ids and the window poses) grow with it, and
landmarks under 2° of parallax or 5 observations are weak and never tracked. Two ideas that sound
right were measured not to be: a far / bearing-only class (a zero-parallax landmark on this rig is
near and unknown, not far) and a self-projection bound on the refresh (the early keyframes' frozen
poses are degrees off, so the later, better geometry fails the bound exactly where it is needed —
that disagreement is the drift the loop repairs). With the defaults the long loop closes on 10 / 19
edges with 106–270 inliers at ratios 0.62–0.89, which also retires the ratio-gate question of task
8.8: its denominator had been full of depthless landmarks. Not tracking the weak ones halves the
verification cost.

The pure-VIO csv is byte-identical with and without the backend (every column but the wall-clock
`track_ms`), and two replays on one build give byte-identical hypotheses, edges and corrected
trajectories (checked again after 9.7). The solve is the Python per-edge loop around SciPy's sparse
solver with the analytic Jacobian; vectorising it is the next step before the backend goes near a
thread.

**Native port: `rust/slamrs-lc` (2026-10-20, `openspec/changes/port-loop-closure-to-rust`).**
The same pipeline as one Rust binary, no Python in the processing path: the slam-rs VIO embedded
by path (locked to the submodule's own `Cargo.lock` — with other dependency versions the poses
differ by centimetres) and the backend ported module for module (`keyframes`, `retrieval`, `klt`,
`pnp`, `posegraph`, `verify`, `backend`). Build and run from the repo root:

```bash
(cd rust && cargo build --release)             # ~4 min the first time; cargo test --release for the unit tests
rust/target/release/slamrs-lc replay datasets/imglog_run6_20260907_143036 datasets/replay_out/rs_lc_run6
.venv/bin/python scripts/slamrs/compare_port.py datasets/replay_out/lc_run6 datasets/replay_out/rs_lc_run6
```

`replay` reads the raw log exactly as `run_slamrs_lc.py` does and writes the same files, so
`compare.py`, `rerun_compare.py --lc-dir` and `compare_port.py` (the parity report, stage by
stage) read its output unchanged. Lucas-Kanade is re-implemented from OpenCV's shape (8-bit
padded pyramid with a bit-exact `pyrDown`, the same criteria and gates), PnP is RANSAC over
Gauss-Newton samples from the odometry guess rather than EPnP, so the backend is held to the
Python outputs within tolerance while the VIO is held to the byte:

| run5 / run6, Python → Rust | |
|---|---|
| VIO csv | byte-identical in every pose column (1762 / 1758 rows) |
| keyframes, landmarks, classes, `n_assoc` | identical |
| accepted edges (across the 70 s loop) | 28 → 42 (11 → 16), 47 → 52 (19 → 20); 24 / 44 in common |
| corrected keyframe positions, median / max difference | 6 mm / 2.7 cm, 4 mm / 4.8 cm |
| first-to-last distance, closed | 0.149 → 0.151 m, 0.127 → 0.131 m |
| verify per keyframe with candidates, median | 508 → 432 ms, 345 → 306 ms (Mac, one thread) |
| pose-graph solve per closure | 0.4–1.1 s → milliseconds |
| whole run6 replay | 102 s: VIO 65 s + backend 46 s |

The port's tracker lets a few more tracks through the forward-backward check (run6 median 164
vs 142 per hypothesis, everything before that stage equal), hence the extra edges; they join the
same places as their neighbours and the corrected trajectories agree within centimetres. Two
replays of one build give byte-identical output. Not ported, by measurement: the appearance route
(ORB + HashBow) and the far / bearing-only class; open as before: the backend on its own thread,
the node cap, the GPU lane (`--features gpu-wgpu`, `--gpu`) measured on the TX2, and the
closed-circuit log.

**Against cuVSLAM (Dell, x86, 2026-11-24).** Both on the same full log, every set: cuVSLAM
through `scripts/vo/replay_raw.sh` (in-process, no bag, deterministic - see vo/), slam-rs through
`slamrs-lc replay`. `rerun_compare.py --lc-dir` draws the four paths, one column each in the
scene's numbers pane:

```bash
rust/target/release/slamrs-lc replay datasets/imglog_run6_20260907_143036 datasets/replay_out/rs_lc_run6
scripts/vo/replay_raw.sh datasets/imglog_run6_20260907_143036 datasets/replay_out/raw_run6_slam0125_performance \
  --multicam-mode performance --slam --slam-primaries 0,1,2,5
.venv/bin/python scripts/slamrs/rerun_compare.py datasets/imglog_run6_20260907_143036 \
  datasets/replay_out/rs_lc_run6/slamrs_vio.csv datasets/replay_out/raw_run6_slam0125_performance \
  --slam-bag datasets/replay_out/raw_run6_slam0125_performance \
  --lc-dir datasets/replay_out/rs_lc_run6 --save datasets/replay_out/run6_raw_vs_slamrs.rrd
```

cuVSLAM's odometry is taken from its SLAM run, so each method is one configuration: its odometry
and its loop closure from the same replay. `plot_methods.py` draws both methods' accuracy and
compute side by side (`datasets/replay_out/methods_run6_run5.png`):

```bash
.venv/bin/python scripts/slamrs/plot_methods.py datasets/replay_out/methods_run6_run5.png \
  --walk "walk 1" datasets/replay_out/rs_lc_run6 datasets/replay_out/raw_run6_slam0125_performance \
  --walk "walk 2" datasets/replay_out/rs_lc_run5 datasets/replay_out/raw_run5_slam0125_performance
```

`--video run6.mp4 --video-speed 4` renders the same scene to an mp4 instead (Rerun cannot export
video): a headless viewer of its own, the time-varying data streamed into it in time order and one
screenshot per frame, so the clip is exactly what the viewer draws. 1920x1080 at 30 fps by default;
the 88 s log at 4x takes 100 s to render.

| run6 / run5, the whole log (0-88 s) | first-to-last | loop closures | per frame set, tracking + loop closure |
|---|---|---|---|
| slam-rs VIO | 0.33 / 0.50 m | – | |
| slam-rs + the port's backend | **0.13 / 0.13 m** | 52 / 40 edges, 20 / 12 of them over 60 s apart | 37 + 54 = 91 / 49 + 63 = 112 ms, one CPU core |
| cuVSLAM odometry, performance | 2.59 / 2.04 m | – | |
| cuVSLAM SLAM, performance `[0,1,2,5]` | 1.71 / 1.13 m | 17 / 21 events | 4 + 39 = 43 / 10 + 121 = 131 ms, GPU |

Compute is the mean per frame set over the log, everything inline (`async_sba` off, SLAM in sync
mode, the port's backend in the replay loop), image preprocessing left out of both (cuVSLAM's
pinhole remap, 5-9 ms; slam-rs's 2x downscale on its prefetch thread). Each figure is one replay
with nothing else running, but with the GPU clock unlocked: two replays of the same cuVSLAM run
differed by up to 2x (run6 81 against 43 ms), slam-rs's by about 10 %. What holds across them is
where the time goes. cuVSLAM's GPU tracking is 5-9x cheaper than slam-rs's VIO on one core; loop
closure is the larger share for both - 97-98 % of the port's backend is verification (the KLT
re-tracking), the pose-graph solve 2-3 % - and cuVSLAM's grows with its keyframes (27 % of run6's
frames, 62 % of run5's). In precision mode cuVSLAM's odometry alone ends 3.19 / 2.19 m from its
start.

The first version of this table (9843732) took cuVSLAM from the replay_host.sh bags, and those
were cut to the IMU motion window (`raw_log_to_bag.py --motion`; run6 7.3-81.5 s of 87.8 s):
cuVSLAM SLAM never saw the end-of-log frames that 19 of slam-rs's 20 long-loop edges on run6 (6 of
12 on run5) are made on, and scored 4.26 / 1.10 m. Given the same frames it does better on run6
and stays about ten times further from its start than slam-rs's backend. Its distances are in its
own scale (0.83 / 0.87× slam-rs's over 1 s windows), which cannot account for that.

On this host the port's VIO csv equals the Python core's built here on 2026-10-16
(`slamrs_run{5,6}_cpu.csv`) in every pose column; run6 accepts the Mac's 52 edges, run5 40
against 42, because run5's VIO differs between x86 and arm64 as the Python builds' did. There is no
tape on these logs, so first-to-last is the only figure; the closed-circuit log still decides the
benefit.

**Performance of the native binary (Mac, Apple M5 Pro, 2026-10-23).** Measured one replay at a
time, `--no-lc` for the lanes, the release profile; `--gpu` is the CubeCL/wgpu frontend lane on
Metal (`cargo build --release --features gpu-wgpu`), whose CPU lane is byte-identical to the
CPU-only build:

| run5 / run6, median per set | CPU, 1 thread | CPU, 4 threads | GPU lane (Metal) |
|---|---|---|---|
| `track()` | 17.1 / 13.5 ms | – / 12.0 ms | 12.5 / 14.6 ms |
| frontend | 12.6 / 7.2 ms | – / 5.4 ms | 7.9 / 8.0 ms |
| estimator | 4.4 / 6.5 ms | – / 6.6 ms | 4.3 / 6.6 ms |
| p95 `track()` | 26.4 / 29.9 ms | – / 28.2 ms | 21.5 / 27.1 ms |
| position vs the CPU lane, RMS after rigid alignment | – | – | 0.2 cm (run6) |

The VIO runs at 3–4× real time on one thread (20 sets/s of log, 13–17 ms per set). The Metal
lane makes the frontend a flat ~8 ms whatever the keypoint count — a win on run5 (12.6 → 7.9 ms),
a loss on run6 (7.2 → 8.0 ms), so on this host the dispatch and readback floor is about where the
CPU frontend already is; the A2000 measurement above (5 ms with locked clocks) is the better
indication of what a discrete GPU gives. The estimator is the same single thread in every lane.
The GPU lane changes the trajectory within upstream's band and closes the same 52 loop edges on
run6 with the same 0.131 m first-to-last.

The whole run6 replay with the backend takes 76 s wall on one thread (log span 88 s): frames
read and halved on a prefetch thread (1.2 s of waiting), VIO 28 s, keyframe records 0.5 s,
backend 46 s. The backend is the cost that matters for real time: per keyframe with candidates
the verification is 306 ms median but 1.2 s p95 and 2.2 s max (run6), the pose-graph solve
19 ms median; on a TX2, several times slower per core, that only fits behind the VIO on its own
thread with cuVSLAM's throttling, or with the KLT verification spread over the cores. The VIO
itself at 13–17 ms per set leaves the 50 ms frame budget to the TX2's slower cores (upstream's
host-to-TX2 ratio for this core is about 5×).

**On the TX2 (2026-10-23, L4T 32.7.6, MAXN, `jetson_clocks`, the binary cross-compiled on the
Mac with `cargo zigbuild --target aarch64-unknown-linux-gnu.2.27 --features gpu-wgpu`, run from
the NVMe).** The GPU lane first crashed inside the driver's SPIR-V compiler
(`libnvidia-glvkspirv`, `FastCellSelectKernel`): cubecl-spirv 0.11.0-pre.3 declares every
implicit shared-memory array as a Workgroup pointer to a Workgroup pointer, which `spirv-val`
rejects and which newer NVIDIA, Mesa and Apple compilers tolerate; the L4T one segfaults.
`rust/patches/cubecl-spirv-0.11.0-pre.3-workgroup-variable.patch` (applied by
`rust/prepare_patches.sh`, pointed at from `rust/Cargo.toml`) swaps the two types back; the Mac's
Metal lane is byte-identical with and without it. With the patch, run6:

| TX2, run6, median per set | CPU, 1 thread | CPU, 4 threads | GPU lane (Vulkan) |
|---|---|---|---|
| reference profile: `track()` | 137 ms | 126 ms | 102 ms |
| reference: frontend / estimator | 77 / 62 ms | 64 / 62 ms | 38 / 63 ms |
| fast profile: `track()` | 74 ms | 65 ms | **39 ms** |
| fast: frontend / estimator | 65 / 2.4 ms | 58 / 2.5 ms | 34 / 2.5 ms |
| fast: p95 `track()` | 192 ms | 182 ms | 158 ms |
| trajectory vs the CPU lane, RMS after rigid alignment | – | – | 0.2 cm |
| loop-closure verify per keyframe, median | 2.6 s | – | – |

The fast profile (`config/slamrs/bev_vio_config_fast.json`: upstream's `fast.json` knobs on our
config - detect only when camera 0 has lost 15 % of its keypoints, solve the newest state alone
between keyframes) is what makes the budget: 39 ms per set on the GPU lane against the 50 ms of
20 fps, with the same 1746 sets tracked and the GPU lane's trajectory within 2 mm of the CPU
lane's. Two things remain before it is real time on the rig. The p95 is the keyframe solve
(120 ms p95, 250 max): the 14 % keyframe sets pay the joint window solve on one core, so the
pipeline needs the frame-of-lag that upstream's `pipeline/lag.rs` provides, or the estimator's
landmark blocks on the worker pool, which upstream added after our pin (`bfd4e17`). And the GPU
frontend's 34 ms is waiting, not kernels. `replay` writes `frontend_breakdown.csv` beside the
poses: the frontend's own stage timers and the GPU lane's seam counters (launches, uploads,
synchronising downloads, with the host time spent in each). Fast profile, 300 sets of run6,
median per set:

| ms per set | Mac GPU (Metal) | TX2 GPU (Vulkan) | TX2 CPU, 1 thread |
|---|---|---|---|
| `track()` | 8.4 | 32.2 | 57.0 |
| pyramid / detect / KLT / stereo | 0.1 / 0.2 / 2.7 / 1.4 | 1.1 / 1.1 / 17.9 / 10.0 | 5.0 / 17.3 / 29.6 / 3.1 |
| inside the 2 synchronising downloads | 3.6 | 24.9 | – |
| launches / uploads per set | 70 / 25 | 70 / 25 | – |

So each set is 70 small launches, 25 uploads and two waits, and on the TX2 those two waits are
25 of the 32 ms while tegrastats shows the GPU executing for about 13 (25 % of the 53 ms mean
set): the rest of the wait is round-trip latency (fence, `map_async`, the runtime's poll-worker
handoffs) on a CPU four to five times slower than the Mac's, during which the GPU has nothing
queued. CubeCL's own kernel profile (`CUBECL_DEBUG_OPTION=profile-medium`, which times each
launch to completion, so it includes per-launch latency) puts the device work at 24 ms per set
over 64 launches: KLT 7.6 ms (12.8 launches), patch building 6.6 (12.8), FAST scores 6.0 (3.4),
pyramid halving 1.3 (12), cell selection 0.9, local maxima 0.7, the storage probe 0.7 (4 per
set, a sanity check worth moving to start-up), finish and backward preparation 0.2. With
tegrastats' 25 % as the lower bound, the GPU computes 13–24 ms of each set; everything above
that is the CPU encoding 70 launches and waiting on two results with nothing queued behind them.
Keeping the frames on the GPU (zero-copy camera buffers) saves only the uploads, 1.1 ms. The
lever is overlap: with the next set's launches submitted before the current set's downloads
are awaited, the set costs the larger of the GPU's 13–24 ms and the CPU's ~10 (encoding,
bookkeeping, estimator), at one frame of latency; upstream's later lookahead and one-wait
submissions do exactly that, and its fused KLT and packed selection cut the launch count.
Re-pinning the submodule is the next step for both. The fast profile costs accuracy on these logs: 7–8 cm
median against the reference trajectory after alignment, run5's first-to-last 0.54 → 0.71 m,
and the loop-closure port then loses the long loop (tasks 4.6: step 1 needs a P3P solver, the
Python EPnP still closes it).

