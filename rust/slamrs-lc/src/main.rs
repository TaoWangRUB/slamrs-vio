//! slamrs-lc: the slam-rs VIO with the loop-closing backend, as one native binary.
//!
//! `replay <log> <out>` mirrors scripts/slamrs/run_slamrs_lc.py: the same raw-log reader, the
//! same VIO call sequence and the same output files, so the Python comparison and Rerun tools
//! read its results unchanged and the Python outputs serve as the fixtures the port is held to.
//!
//! `live` runs the same VIO on frames and IMU samples as they arrive over the link (link.rs);
//! `feed` plays a recorded log into it in the rig's place, `watch` prints the poses it sends.

mod backend;
mod config;
mod feed;
mod fmtg;
mod geom;
mod keyframes;
mod klt;
mod link;
mod live;
mod log;
mod pnp;
mod posegraph;
mod retrieval;
mod verify;
mod vio;

use std::fs;
use std::io::Write;
use std::path::PathBuf;
use std::process::ExitCode;
use std::time::Instant;

use clap::{Parser, Subcommand};

#[derive(Debug, Parser)]
#[command(
    name = "slamrs-lc",
    version,
    about = "slam-rs VIO with the BEV loop-closing backend"
)]
struct Cli {
    #[command(subcommand)]
    command: Command,
}

#[derive(Debug, Subcommand)]
enum Command {
    /// Print the versions of this binary and of the slam-rs core it embeds.
    Version,
    /// Replay a raw log (log_rig.sh directory) through the VIO, with the backend beside it.
    Replay {
        /// The imglog directory: camN.raw, camN_index.csv, imu0.csv, geometry.txt.
        log: PathBuf,
        /// Output directory: slamrs_vio.csv and the loop-closure files.
        out: PathBuf,
        /// Stop after this many framesets (0 = all).
        #[arg(long, default_value_t = 0)]
        max_sets: usize,
        /// CPU frontend worker threads (the estimator is always one thread).
        #[arg(long, default_value_t = 1)]
        threads: usize,
        /// CubeCL/wgpu frontend lane (binary built with --features gpu-wgpu).
        #[arg(long)]
        gpu: bool,
        /// slam-rs calibration JSON (Basalt format).
        #[arg(long, default_value = "config/slamrs/bev_calib_s2.json")]
        calib: PathBuf,
        /// slam-rs VIO config JSON.
        #[arg(long, default_value = "config/slamrs/bev_vio_config.json")]
        config: PathBuf,
        /// Loop-closure parameters.
        #[arg(long, default_value = "config/slamrs/bev_lc_config.json")]
        lc_config: PathBuf,
        /// VIO only: write slamrs_vio.csv and stop.
        #[arg(long)]
        no_lc: bool,
    },
    /// The VIO on cameras and IMU as they arrive over the link. Stop it with Ctrl-C.
    Live {
        /// Where sources and subscribers connect: tcp:HOST:PORT, unix:/PATH or unix:@NAME.
        #[arg(long, default_value = link::DEFAULT_ENDPOINT)]
        listen: link::Endpoint,
        /// Output directory: slamrs_vio.csv, live_sets.csv, live_summary.json.
        #[arg(long)]
        out: Option<PathBuf>,
        /// What to do when sets arrive faster than they are tracked.
        #[arg(long, value_enum, default_value_t = live::Policy::Newest)]
        policy: live::Policy,
        /// How the VIO starts. `still`: on the first frameset that follows two still seconds,
        /// whether the rig then moves or not. `motion`: the same, except that a rig that lies
        /// still is waited for - the VIO starts on the last frameset before it moves. Both
        /// measure the bias and gravity over the two seconds and take their mean as the start
        /// attitude. `replay`: as the replay does, from the first two seconds of the IMU
        /// stream and the one sample at the first frameset - a log fed with --policy all then
        /// gives the replay's poses to the byte.
        #[arg(long, value_enum, default_value_t = live::Start::Motion)]
        start: live::Start,
        /// Do not track synthetic framesets before listening. The first real frameset then
        /// pays for what they would have: about a second on the GPU lane.
        #[arg(long)]
        no_warmup: bool,
        /// Sets that may wait: for the tracker or for their IMU samples (newest), or for the
        /// tracker before the sender is held back (all).
        #[arg(long, default_value_t = 4)]
        queue: usize,
        /// CPU frontend worker threads (the estimator is always one thread).
        #[arg(long, default_value_t = 1)]
        threads: usize,
        /// CubeCL/wgpu frontend lane (binary built with --features gpu-wgpu).
        #[arg(long)]
        gpu: bool,
        /// slam-rs calibration JSON (Basalt format).
        #[arg(long, default_value = "config/slamrs/bev_calib_s2.json")]
        calib: PathBuf,
        /// slam-rs VIO config JSON; the fast profile is what keeps up on the TX2.
        #[arg(long, default_value = "config/slamrs/bev_vio_config_fast.json")]
        config: PathBuf,
        /// Calibrated camera-IMU lag in nanoseconds: t_imu = t_cam + lag.
        #[arg(long, default_value_t = log::IMU_LAG_NS)]
        imu_lag_ns: i64,
        /// The rig must stand this still for the two seconds the start is measured over:
        /// largest gyro standard deviation of an axis, rad/s (0 = do not check).
        #[arg(long, default_value_t = 0.08)]
        rest_gyro_std: f64,
        /// The same for the accelerometer, m/s2 (0 = do not check).
        #[arg(long, default_value_t = 0.5)]
        rest_accel_std: f64,
        /// --start motion: the rig lies still while its last two seconds stay below this, and
        /// the VIO waits; above it the rig is in a hand or moving, and the VIO starts. Largest
        /// gyro standard deviation of an axis, rad/s (0 = do not check). Lying, the rig reads
        /// 0.001-0.005; held still in a hand, 0.013 and more.
        #[arg(long, default_value_t = 0.01)]
        move_gyro_std: f64,
        /// The same for the accelerometer, m/s2 (0 = do not check). It tells a hand from a
        /// table badly (lying, the rig reads 0.03-0.14; in a hand, 0.09 and more), so it is
        /// set above what the rig reads lying: it is there for a start without rotation.
        #[arg(long, default_value_t = 0.25)]
        move_accel_std: f64,
        /// How long a set waits for the IMU samples that cover it before it is dropped.
        #[arg(long, default_value_t = 200)]
        imu_wait_ms: u64,
        /// Seconds between status lines (0 = none).
        #[arg(long, default_value_t = 5.0)]
        status_s: f64,
        /// Exit when the source has sent its last message and left (for `feed`).
        #[arg(long)]
        once: bool,
    },
    /// Play a recorded log into `live`, in the rig's place.
    Feed {
        /// The imglog directory.
        log: PathBuf,
        #[arg(long, default_value = link::DEFAULT_ENDPOINT)]
        to: link::Endpoint,
        /// Speed relative to the recording.
        #[arg(long, default_value_t = 1.0)]
        rate: f64,
        /// No clock: send as fast as the receiver takes it (with `live --policy all`).
        #[arg(long)]
        lossless: bool,
        /// Send every Nth set: 2 turns a 20 fps log into a 10 fps camera.
        #[arg(long, default_value_t = 1)]
        every: usize,
        /// First set to send. Above 0 the IMU starts 2.5 s before it, as on a rig switched on
        /// at that moment.
        #[arg(long, default_value_t = 0)]
        start_set: usize,
        /// Stop after this many sets (0 = all).
        #[arg(long, default_value_t = 0)]
        max_sets: usize,
        /// How long after its exposure a frame leaves the capture pipeline. Negative plays an
        /// IMU that arrives later than the frames.
        #[arg(long, default_value_t = 25.0, allow_negative_numbers = true)]
        frame_delay_ms: f64,
    },
    /// Subscribe to a running `live` and print its poses as CSV.
    Watch {
        #[arg(long, default_value = link::DEFAULT_ENDPOINT)]
        from: link::Endpoint,
        /// Stop after this many poses (0 = until `live` stops).
        #[arg(long, default_value_t = 0)]
        max: usize,
    },
    /// Write a log at the VIO's resolution: a quarter of the bytes, the same replay.
    Halve { log: PathBuf, out: PathBuf },
    /// Parity debugging: dump the prepared IMU samples and the halved frames of one set, so they
    /// can be compared with what run_slamrs.py feeds the same core.
    DebugDump {
        log: PathBuf,
        out: PathBuf,
        #[arg(long, default_value_t = 0)]
        set: usize,
    },
}

fn debug_dump(log_dir: &PathBuf, out: &PathBuf, set: usize) -> Result<(), String> {
    let log = log::RawLog::open(log_dir).map_err(|e| e.to_string())?;
    fs::create_dir_all(out).map_err(|e| e.to_string())?;
    let mut f = fs::File::create(out.join("imu_prepared.csv")).map_err(|e| e.to_string())?;
    for i in 0..log.imu.t.len() {
        let (g, a) = (log.imu.gyr[i], log.imu.acc[i]);
        writeln!(
            f,
            "{},{:.17e},{:.17e},{:.17e},{:.17e},{:.17e},{:.17e}",
            log.imu.t[i], g[0], g[1], g[2], a[0], a[1], a[2]
        )
        .map_err(|e| e.to_string())?;
    }
    let (t, offs) = log.sets[set];
    println!(
        "set {set}: stamp {t} offsets {offs:?} ({} sets)",
        log.sets.len()
    );
    for (k, frame) in log.frames(&offs).iter().enumerate() {
        fs::write(out.join(format!("cam{}.raw", k + 1)), frame).map_err(|e| e.to_string())?;
    }
    println!("frames {}x{} written", log.out_width(), log.out_height());
    Ok(())
}

fn replay(
    log_dir: &PathBuf,
    out: &PathBuf,
    max_sets: usize,
    threads: usize,
    gpu: bool,
    calib: &PathBuf,
    config: &PathBuf,
    lc_config: &PathBuf,
    no_lc: bool,
) -> Result<(), String> {
    let log = log::RawLog::open(log_dir).map_err(|e| e.to_string())?;
    println!(
        "{} complete sets of {} cam1 frames; IMU {} samples, |a|rest {:.3}",
        log.sets.len(),
        log.n_cam1,
        log.imu.t.len(),
        log.imu.a0_norm
    );
    let calib_text = fs::read_to_string(calib).map_err(|e| format!("{}: {e}", calib.display()))?;
    let config_text =
        fs::read_to_string(config).map_err(|e| format!("{}: {e}", config.display()))?;
    let lc = config::LcConfig::from_json(
        &fs::read_to_string(lc_config).map_err(|e| format!("{}: {e}", lc_config.display()))?,
    )
    .map_err(|e| format!("{}: {e}", lc_config.display()))?;
    let calibration: slam_rs::calib::Calibration<f64> =
        slam_rs::calib::Calibration::from_json_str(&calib_text).map_err(|e| e.to_string())?;
    let rig = geom::Rig::new(&calibration, lc.features.theta_max_deg)?;
    let mut vio = vio::Vio::new(&calib_text, &config_text, threads, gpu)?;
    println!(
        "slam-rs lane: {}  threads={threads}",
        if vio.gpu() { "gpu" } else { "cpu" }
    );
    fs::create_dir_all(out).map_err(|e| format!("{}: {e}", out.display()))?;
    let n_sets = if max_sets > 0 {
        max_sets.min(log.sets.len())
    } else {
        log.sets.len()
    };
    let (w, h) = (log.out_width(), log.out_height());
    let mut tracker = keyframes::KeyframeTracker::new(&lc.features);
    let mut backend = if no_lc {
        None
    } else {
        Some(backend::LoopClosureBackend::new(lc.clone(), w, h))
    };
    let mut frames_out: Vec<(i64, geom::Pose, i64)> = Vec::with_capacity(n_sets);
    let mut n_kf = 0usize;
    let t0 = Instant::now();
    // wall time per stage of the loop, to see what surrounds track()
    let mut st = [0.0f64; 6]; // frames, imu, track, snapshot, tracker, backend
    let mut rows: Vec<String> = Vec::with_capacity(n_sets);
    let mut fe_rows: Vec<String> = Vec::with_capacity(n_sets);
    let mut ii = 0usize;
    let imu = &log.imu;
    // the frames are read and halved on their own thread, a few sets ahead: on the rig they come
    // from the cameras, so their cost is replay overhead, not VIO time
    let (tx, rx) = std::sync::mpsc::sync_channel::<(usize, Vec<Vec<u8>>)>(4);
    let reader_dir = log_dir.clone();
    let reader = std::thread::spawn(move || -> Result<(), String> {
        let log2 = log::RawLog::open(&reader_dir).map_err(|e| e.to_string())?;
        for n in 0..n_sets {
            let (_, offs) = log2.sets[n];
            if tx.send((n, log2.frames(&offs))).is_err() {
                break;
            }
        }
        Ok(())
    });
    for n in 0..n_sets {
        let (t, offs) = log.sets[n];
        let _ = offs;
        // IMU samples up to 20 ms past the frame, as run_slamrs.py pushes them
        let ts = Instant::now();
        let j = imu.t.partition_point(|&x| x < t + 20_000_000);
        if j > ii {
            vio.push_imu_batch(&imu.t[ii..j], &imu.gyr[ii..j], &imu.acc[ii..j])
                .map_err(|e| e.to_string())?;
            ii = j;
        }
        st[1] += ts.elapsed().as_secs_f64();
        let ts = Instant::now();
        let (nn, frames) = rx
            .recv()
            .map_err(|_| "frame reader stopped early".to_string())?;
        debug_assert_eq!(nn, n);
        st[0] += ts.elapsed().as_secs_f64();
        let seam0 = vio::Vio::seam();
        let tc = Instant::now();
        let r = vio.track(t, &frames, w, h).map_err(|e| e.to_string())?;
        let dt_ms = tc.elapsed().as_secs_f64() * 1e3;
        let seam1 = vio::Vio::seam();
        {
            let b = vio.frontend_breakdown_ms();
            let mut row = format!(
                "{t},{dt_ms:.3},{:.3},{:.3},{:.3},{:.3},{:.3}",
                b[0], b[1], b[2], b[3], b[4]
            );
            for k in 0..4 {
                row.push_str(&format!(
                    ",{},{:.3}",
                    seam1[k].0 - seam0[k].0,
                    seam1[k].1 - seam0[k].1
                ));
            }
            fe_rows.push(row);
        }
        st[2] += dt_ms * 1e-3;
        let ts = Instant::now();
        let snap = vio.snapshot();
        st[3] += ts.elapsed().as_secs_f64();
        let (nobs, nlm, est_ms) = snap.as_ref().map_or((0, 0, 0.0), |s| {
            (s.num_observations, s.landmark_ids.len(), s.est_ms)
        });
        let fe_ms = vio.frontend_ms();
        rows.push(vio::csv_row(t, &r, nobs, nlm, dt_ms, fe_ms, est_ms));
        frames_out.push((
            t,
            geom::pose7_to_iso(&r.world_from_rig),
            vio::status_int(r.status),
        ));
        if let (Some(snap), Some(b)) = (snap.as_ref(), backend.as_mut()) {
            let ts = Instant::now();
            let flow = vio.flow_frame();
            let new_kf = tracker.update(t, &frames, snap, flow.as_ref(), &rig);
            st[4] += ts.elapsed().as_secs_f64();
            let ts = Instant::now();
            for idx in new_kf {
                n_kf += 1;
                if let Some(hy) = b.on_keyframe(&mut tracker.done, idx, &rig) {
                    println!(
                        "  LOOP kf {} -> {} ({}) inliers {}/{} ratio {:.2} best pair {}-{}",
                        hy.cur,
                        hy.cand,
                        hy.route,
                        hy.inliers2,
                        hy.tracked,
                        hy.ratio,
                        hy.best_pair.0 + 1,
                        hy.best_pair.1 + 1
                    );
                }
            }
            st[5] += ts.elapsed().as_secs_f64();
        }
        if n % 100 == 0 {
            let p = r.world_from_rig;
            println!(
                "{n:5} t={:6.2}s status={} pos=[{:.3} {:.3} {:.3}] lm={nlm} obs={nobs} kf={n_kf} track={dt_ms:.1}ms",
                (t - log.sets[0].0) as f64 / 1e9,
                vio::status_int(r.status),
                p[0],
                p[1],
                p[2]
            );
        }
    }
    drop(rx);
    reader
        .join()
        .map_err(|_| "frame reader panicked".to_string())??;
    if let Some(b) = backend.as_mut() {
        let ts = Instant::now();
        for idx in tracker.flush() {
            n_kf += 1;
            b.on_keyframe(&mut tracker.done, idx, &rig);
        }
        st[5] += ts.elapsed().as_secs_f64();
    }
    println!(
        "stages (s): frames (wait) {:.1}  imu {:.1}  track {:.1}  snapshot {:.1}  keyframe tracker {:.1}  backend {:.1}  total {:.1}",
        st[0],
        st[1],
        st[2],
        st[3],
        st[4],
        st[5],
        t0.elapsed().as_secs_f64()
    );
    let path = out.join("slamrs_vio.csv");
    let mut f = fs::File::create(&path).map_err(|e| format!("{}: {e}", path.display()))?;
    writeln!(f, "{}", vio::CSV_HEADER).map_err(|e| e.to_string())?;
    for row in &rows {
        writeln!(f, "{row}").map_err(|e| e.to_string())?;
    }
    {
        let path = out.join("frontend_breakdown.csv");
        let mut f = fs::File::create(&path).map_err(|e| format!("{}: {e}", path.display()))?;
        writeln!(f, "t_ns,track_ms,pyramid_ms,detect_ms,klt_ms,stereo_ms,imu_ms,launches,launch_ms,uploads,upload_ms,reads_track,read_track_ms,reads_detect,read_detect_ms").map_err(|e| e.to_string())?;
        for row in &fe_rows {
            writeln!(f, "{row}").map_err(|e| e.to_string())?;
        }
    }
    println!(
        "wrote {}: {} poses in {:.0} s; {n_kf} keyframes",
        path.display(),
        rows.len(),
        t0.elapsed().as_secs_f64()
    );
    let Some(mut b) = backend else {
        return Ok(());
    };
    b.finish();
    let s = b.write(out, &tracker.done, &frames_out)?;
    println!(
        "loop closure: {} keyframes, {} hypotheses, {} accepted, {} dropped; feat {:.1} ms, verify {:.1} ms median",
        s.keyframes,
        s.hypotheses,
        s.accepted,
        s.dropped.len(),
        s.feat_ms_median,
        s.verify_ms_median
    );
    Ok(())
}

fn done(r: Result<(), String>) -> ExitCode {
    match r {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("error: {e}");
            ExitCode::FAILURE
        }
    }
}

fn main() -> ExitCode {
    match Cli::parse().command {
        Command::Version => {
            println!(
                "slamrs-lc {} (slam-rs core {})",
                env!("CARGO_PKG_VERSION"),
                slam_rs::VERSION
            );
            ExitCode::SUCCESS
        }
        Command::Replay {
            log,
            out,
            max_sets,
            threads,
            gpu,
            calib,
            config,
            lc_config,
            no_lc,
        } => {
            match replay(
                &log, &out, max_sets, threads, gpu, &calib, &config, &lc_config, no_lc,
            ) {
                Ok(()) => ExitCode::SUCCESS,
                Err(e) => {
                    eprintln!("error: {e}");
                    ExitCode::FAILURE
                }
            }
        }
        Command::DebugDump { log, out, set } => done(debug_dump(&log, &out, set)),
        Command::Live {
            listen,
            out,
            policy,
            start,
            no_warmup,
            queue,
            threads,
            gpu,
            calib,
            config,
            imu_lag_ns,
            rest_gyro_std,
            rest_accel_std,
            move_gyro_std,
            move_accel_std,
            imu_wait_ms,
            status_s,
            once,
        } => done(live::run(&live::LiveArgs {
            listen,
            out,
            calib,
            config,
            threads,
            gpu,
            policy,
            start,
            warmup: !no_warmup,
            queue,
            imu_lag_ns,
            rest_gyro_std,
            rest_accel_std,
            move_gyro_std,
            move_accel_std,
            imu_wait_ms,
            status_s,
            once,
        })),
        Command::Feed {
            log,
            to,
            rate,
            lossless,
            every,
            start_set,
            max_sets,
            frame_delay_ms,
        } => done(feed::run(&feed::FeedArgs {
            log,
            to,
            rate,
            lossless,
            every,
            start_set,
            max_sets,
            frame_delay_ms,
        })),
        Command::Watch { from, max } => done(live::watch(&from, max)),
        Command::Halve { log, out } => done(feed::halve_log(&log, &out)),
    }
}
