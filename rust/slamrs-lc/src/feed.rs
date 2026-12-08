//! `slamrs-lc feed`: a recorded log played into `live` over the link, in the rig's place.
//!
//! Every message goes out when the rig would have delivered it: an IMU sample at its own stamp,
//! a camera frame `--frame-delay-ms` after its exposure (the capture pipeline's latency), both
//! scaled by `--rate`. `--lossless` drops the clock and lets the receiver set the pace instead,
//! which with `live --policy all` reproduces the replay.
//!
//! `slamrs-lc halve` writes the log at the VIO's resolution: a quarter of the bytes, the same
//! result. That is what makes a whole walk playable at the camera rate from the TX2's page cache.
use std::fs;
use std::io::{BufWriter, Write};
use std::path::{Path, PathBuf};
use std::sync::mpsc::sync_channel;
use std::time::{Duration, Instant};

use crate::link::{self, Endpoint, Stream};
use crate::log::{CAMERAS, RawLog, SCALE, parse_imu_raw};

/// With `--start-set`, how long before the first frameset the IMU stream begins.
const IMU_LEAD_NS: i64 = 2_500_000_000;

pub struct FeedArgs {
    pub log: PathBuf,
    pub to: Endpoint,
    pub rate: f64,
    pub lossless: bool,
    pub every: usize,
    pub start_set: usize,
    pub max_sets: usize,
    pub frame_delay_ms: f64,
}

pub fn run(a: &FeedArgs) -> Result<(), String> {
    let log = RawLog::open(&a.log).map_err(|e| e.to_string())?;
    let imu = parse_imu_raw(&a.log.join("imu0.csv")).map_err(|e| e.to_string())?;
    let mut picks: Vec<usize> = (a.start_set..log.sets.len())
        .step_by(a.every.max(1))
        .collect();
    if a.max_sets > 0 {
        picks.truncate(a.max_sets);
    }
    if picks.is_empty() {
        return Err("no framesets to send".into());
    }
    let mut conn = Stream::connect_retry(&a.to, Duration::from_secs(15))
        .map_err(|e| format!("{}: {e}", a.to))?;
    link::write_hello(&mut conn, "source", "feed", "log").map_err(|e| e.to_string())?;
    let (w, h) = (log.out_width() as u32, log.out_height() as u32);
    println!(
        "feed: {} of {} sets ({}x{}), {} IMU samples -> {}; {}",
        picks.len(),
        log.sets.len(),
        w,
        h,
        imu.t.len(),
        a.to,
        if a.lossless {
            "lossless, at the receiver's pace".to_string()
        } else {
            format!("at {} x the recorded rate", a.rate)
        }
    );

    // frames are read and halved a few sets ahead, off the sending thread
    let (tx, rx) = sync_channel::<Vec<Vec<u8>>>(4);
    let (dir, picks2) = (a.log.clone(), picks.clone());
    let reader = std::thread::spawn(move || -> Result<(), String> {
        let log2 = RawLog::open(&dir).map_err(|e| e.to_string())?;
        for &n in &picks2 {
            if tx.send(log2.frames(&log2.sets[n].1)).is_err() {
                break;
            }
        }
        Ok(())
    });

    let delay_ns = (a.frame_delay_ms * 1e6) as i64;
    // From the middle of a log the IMU starts shortly before the first set, as a rig switched
    // on at that moment would: `live` then has to find its rest in what follows.
    let mut ii = 0usize;
    if a.start_set > 0 {
        let from = log.sets[picks[0]].0 - IMU_LEAD_NS;
        ii = imu.t.partition_point(|&t| t < from);
    }
    if ii >= imu.t.len() {
        return Err("no IMU samples at or after the first frameset".into());
    }
    let t_first = imu.t[ii].min(log.sets[picks[0]].0 + delay_ns);
    let wall0 = Instant::now();
    let mut late = Duration::ZERO;
    let mut pace = |event_t: i64| {
        if a.lossless {
            return;
        }
        let target = Duration::from_secs_f64((event_t - t_first).max(0) as f64 * 1e-9 / a.rate);
        let now = wall0.elapsed();
        if target > now {
            std::thread::sleep(target - now);
        } else {
            late = late.max(now - target);
        }
    };
    let io = |e: std::io::Error| format!("{}: {e}", a.to);
    let mut seq = 1u64;
    let mut send_t = 0i64;
    for (k, &n) in picks.iter().enumerate() {
        send_t = log.sets[n].0 + delay_ns;
        // the samples the IMU has delivered by the time this set leaves the capture pipeline
        while ii < imu.t.len() && imu.t[ii] <= send_t {
            pace(imu.t[ii]);
            link::write_imu(&mut conn, seq, imu.t[ii], &imu.acc[ii], &imu.gyr[ii]).map_err(io)?;
            seq += 1;
            ii += 1;
        }
        let frames = rx
            .recv()
            .map_err(|_| "frame reader stopped early".to_string())?;
        pace(send_t);
        for (c, px) in frames.iter().enumerate() {
            link::write_frame(
                &mut conn,
                seq,
                log.set_stamps[n][c],
                c as u16,
                SCALE as u16,
                w,
                h,
                px,
            )
            .map_err(io)?;
            seq += 1;
        }
        if k % 200 == 0 {
            println!(
                "feed: set {k} of {}  t={:.2} s  wall {:.1} s",
                picks.len(),
                (log.sets[n].0 - log.sets[picks[0]].0) as f64 * 1e-9,
                wall0.elapsed().as_secs_f64()
            );
        }
    }
    // the samples that cover the last set
    while ii < imu.t.len() && imu.t[ii] <= send_t + 100_000_000 {
        pace(imu.t[ii]);
        link::write_imu(&mut conn, seq, imu.t[ii], &imu.acc[ii], &imu.gyr[ii]).map_err(io)?;
        seq += 1;
        ii += 1;
    }
    link::write_end(&mut conn, seq).map_err(io)?;
    conn.flush().map_err(io)?;
    drop(conn);
    drop(rx);
    reader
        .join()
        .map_err(|_| "frame reader panicked".to_string())??;
    let span = (log.sets[picks[picks.len() - 1]].0 - log.sets[picks[0]].0) as f64 * 1e-9;
    println!(
        "feed: sent {} sets spanning {span:.1} s in {:.1} s{}",
        picks.len(),
        wall0.elapsed().as_secs_f64(),
        if a.lossless {
            String::new()
        } else {
            format!(
                "; latest message {:.1} ms behind its time",
                late.as_secs_f64() * 1e3
            )
        }
    );
    Ok(())
}

/// Write `src` at half size into `dst`: every indexed frame halved, the stamps and the IMU as
/// they are. A replay of the result equals a replay of the original.
pub fn halve_log(src: &Path, dst: &Path) -> Result<(), String> {
    let log = RawLog::open(src).map_err(|e| e.to_string())?;
    if log.scale != 1 {
        return Err(format!(
            "{} is already at scale {}",
            src.display(),
            log.scale
        ));
    }
    let err = |p: &Path, e: std::io::Error| format!("{}: {e}", p.display());
    fs::create_dir_all(dst).map_err(|e| err(dst, e))?;
    let (ow, oh) = (log.out_width(), log.out_height());
    for c in 0..CAMERAS {
        let index = log.index(c).map_err(|e| e.to_string())?;
        let raw_path = dst.join(format!("cam{}.raw", c + 1));
        let idx_path = dst.join(format!("cam{}_index.csv", c + 1));
        let mut raw = BufWriter::new(fs::File::create(&raw_path).map_err(|e| err(&raw_path, e))?);
        let mut idx = BufWriter::new(fs::File::create(&idx_path).map_err(|e| err(&idx_path, e))?);
        writeln!(
            idx,
            "# stamp_ns is the exposure midpoint; offset is the byte offset of\n# this frame in cam{}.raw (halved by slamrs-lc halve)\nstamp_ns,offset",
            c + 1
        )
        .map_err(|e| err(&idx_path, e))?;
        for (k, &(t, off)) in index.iter().enumerate() {
            raw.write_all(&log.frame(c, off))
                .map_err(|e| err(&raw_path, e))?;
            writeln!(idx, "{t},{}", k * ow * oh).map_err(|e| err(&idx_path, e))?;
        }
        raw.flush().map_err(|e| err(&raw_path, e))?;
        idx.flush().map_err(|e| err(&idx_path, e))?;
        println!("halve: cam{} {} frames", c + 1, index.len());
    }
    let geo = dst.join("geometry.txt");
    fs::write(
        &geo,
        format!(
            "width {ow}\nheight {oh}\nencoding mono8\nbytes_per_frame {}\ncameras {CAMERAS}\nscale {SCALE}\n",
            ow * oh
        ),
    )
    .map_err(|e| err(&geo, e))?;
    for name in ["imu0.csv", "range0.csv"] {
        let from = src.join(name);
        if from.exists() {
            fs::copy(&from, dst.join(name)).map_err(|e| err(&from, e))?;
        }
    }
    println!("halve: wrote {} at {ow}x{oh}", dst.display());
    Ok(())
}
