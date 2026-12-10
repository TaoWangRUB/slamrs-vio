# slamrs-vio

Visual-inertial odometry for the BEV four-camera rig (4x IMX296 fisheye + MPU-9250 on a Jetson
TX2), as one native binary: `slamrs-lc`. It runs the [slam-rs](https://github.com/rerun-io/examples-monorepo/tree/main/packages/slam-rs)
VIO core (a Rust port of Basalt's square-root VIO: any number of cameras, no overlap needed,
CPU or GPU frontend) on the rig's raw logs, with a loop-closing backend beside it.

Split out of [BEV_Jetson](https://github.com/TaoWangRUB/BEV_Jetson) on 2026-12-08 with the
history of its files. The rig itself (capture, trigger, calibration, cuVSLAM) stays there; this
repo is the VIO.

| | state |
|---|---|
| Replay of a raw log, every set, deterministic | works: same log, same bytes |
| Loop closure (4-DoF pose graph on the VIO's keyframes) | works offline, inline in the replay |
| GPU frontend lane (CubeCL / wgpu) | works on the laptop, the Mac and the TX2 |
| Live (`slamrs-lc live`: cameras + IMU as they arrive, a pose per tracked set) | works fed from a log and on the rig on the bench; not yet carried on a walk |

## Performance

run6 is an 88 s indoor walk of 40 m that ends where it started (1758 camera sets at 20 fps).
Replayed, the VIO costs 48-52 ms per camera set on the TX2 (GPU lane, fast profile) and ends
run6 0.23-0.31 m from its start, as on the laptop. Live:

| | sets tracked | pose age, median | run6 first-to-last |
|---|---|---|---|
| laptop (CPU lane), run6 fed at 20 fps | 99 % | 25 ms | 0.32 m |
| TX2 (GPU lane), run6 fed at 20 fps | 85-86 % (17 Hz) | 45 ms | 0.28-0.37 m |
| TX2 (GPU lane), run6 fed at 10 fps | 98 % | 41 ms | 0.26 m |
| TX2 on the rig, standing on the bench | 99-100 % (20 Hz) | 27-35 ms | - |

Pose age is the time from a set's last frame arriving to its pose. Not yet carried on a walk.
Details: [docs/live-link.md](docs/live-link.md),
[openspec/changes/add-live-vio/tasks.md](openspec/changes/add-live-vio/tasks.md), and up to
the split [docs/measurements.md](docs/measurements.md).

Against cuVSLAM, on the same frames of two walks (laptop replays, each with its loop closure):

![slam-rs + loop closure vs cuVSLAM SLAM](docs/slamrs_vs_cuvslam.png)

## Build and run

```bash
git clone git@github.com:TaoWangRUB/slamrs-vio.git && cd slamrs-vio
scripts/setup.sh                 # pinned core (sparse), dependency patches, cargo build; GPU=1 adds the GPU lane
rust/target/release/slamrs-lc replay <imglog dir> <out dir>              # VIO + loop closure
rust/target/release/slamrs-lc replay <imglog dir> <out dir> --no-lc \
    --config config/slamrs/bev_vio_config_fast.json --gpu               # what fits the TX2
(cd rust && cargo test --release)

rust/target/release/slamrs-lc live --out <out dir>      # the VIO on live data: waits for its sources
rust/target/release/slamrs-lc feed <imglog dir>         # a recorded log in the rig's place
rust/target/release/slamrs-lc watch                     # the poses of a running live
scripts/check_live.sh <run6 imglog dir>                 # the live VIO's checks, each with a verdict
scripts/deploy_tx2.sh                                   # cross-compile, copy to the TX2
```

Run it from the repo root: the calibration and configs default to `config/slamrs/`. An
`<imglog dir>` is a recording made by `scripts/log_rig.sh` in BEV_Jetson (`camN.raw`,
`camN_index.csv`, `imu0.csv`, `geometry.txt`). `replay` writes `slamrs_vio.csv` (one pose per
camera set) and, with loop closure, `slamrs_lc.csv`, `keyframes_lc.csv`, `loop_edges.csv`,
`hypotheses.csv`, `timings.csv`.

On the rig the sources are BEV_Jetson's capture and IMU nodes: `scripts/vio_rig.sh` there
starts them and `live` together. Leave the rig at rest when it starts: the VIO waits for the
rig to move and starts then.

Needs: Rust 1.85 or later, Python 3.10 or later (only to prepare a dependency patch), git 2.25
or later. For the TX2 the binary is cross-compiled (`scripts/deploy_tx2.sh`:
`cargo zigbuild --target aarch64-unknown-linux-gnu.2.27 --features gpu-wgpu`).

## Layout

| path | what |
|---|---|
| `rust/slamrs-lc/` | the binary: raw-log reader, VIO wrapper, the live VIO and its link, keyframe records, KLT verification, PnP, pose graph |
| `link/cpp/` | the rig's side of the live link in one C++14 header, and `link_tool` to check it without a rig |
| `rust/patches/` | our one dependency patch (cubecl-spirv, needed by the TX2's Vulkan compiler) |
| `config/slamrs/` | rig calibration for slam-rs (`bev_calib_s2.json`), VIO profiles (reference, fast), loop-closure parameters |
| `scripts/slamrs/` | Python tools: the reference runner and backend the port is held to, comparison and Rerun viewers, calibration export |
| `third_party/rerun-examples` | the slam-rs core, a pinned submodule; only `packages/slam-rs` is checked out |
| `openspec/` | specs and changes |
| `docs/live-link.md` | the live VIO: wire format, what it drops, how it starts, the checks it is held to |
| `docs/measurements.md` | every measurement up to the split |

## The core is not ours

`slam-rs` is developed by Rerun in their examples monorepo, which carries no licence. So it is
a submodule pinned to one commit, never copied here, and anything we need changed in it goes
in as a patch applied at build time. The VIO is held to the byte across builds of one pin;
re-pinning changes the trajectories by centimetres and needs the measurements redone.

## Python tools

The tools in `scripts/slamrs/` need `numpy`, `scipy`, `opencv-python`, `pyyaml`, and for the
viewers `rerun-sdk` and `matplotlib`. `make_calib.py` and `fit_kb4.py` read the rig's own
calibration from a BEV_Jetson checkout: `BEV_DIR`, by default `../BEV`.
