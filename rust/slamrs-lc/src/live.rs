//! `slamrs-lc live`: the VIO on camera frames and IMU samples as they arrive over the link.
//!
//! The same call sequence as `replay` - the rest correction over two seconds of IMU, every
//! sample up to 20 ms past a frameset pushed before it is tracked - so a log fed without loss
//! (`feed --lossless`, `--policy all --start replay`) gives the replay's poses to the byte.
//!
//! Two things differ live. Which sets are tracked: with `--policy newest` the tracker takes the
//! newest set the IMU covers when it is free, and the ones that arrived meanwhile are dropped
//! and counted. And the start: a replay starts where its log starts; a live VIO has to choose.
//! It starts on a frameset that follows two seconds at rest, measures the correction over
//! those two seconds, and gives the core their mean as the reading its start attitude is taken
//! from - the core takes it from one sample, and one sample is off by its noise. With
//! `--start motion`, the default, a rig that lies still is waited for, and that frameset is
//! the last one before it moves: the four cameras barely overlap, so a rig that stands still
//! gives the VIO no depth, and one that was started standing drifts on its IMU until the drift
//! itself passes for parallax.
//!
//! Threads: one per connection reads messages into the inbox (IMU samples, and frames through
//! the assembler into sets); this thread owns the VIO and does everything else.
use std::collections::VecDeque;
use std::io::{self, BufWriter, Read, Write};
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{SyncSender, TrySendError, sync_channel};
use std::sync::{Arc, Condvar, Mutex, MutexGuard};
use std::time::{Duration, Instant};

use crate::link::{self, Endpoint, Listener, Stream};
use crate::log::{REST_NS, RestCalib, SET_TOL_NS};
use crate::vio;

/// IMU samples up to this far past a frameset are pushed before it is tracked, as the replay does.
const IMU_AHEAD_NS: i64 = 20_000_000;
/// Incomplete sets kept while their missing frames may still arrive.
const MAX_GROUPS: usize = 8;
/// The start: samples kept beyond the two seconds of rest, for sets that wait their turn; and
/// how long ago a rest may have ended and still be what the rig starts to move from.
const REST_SPARE_NS: i64 = 1_000_000_000;
/// The start: fewer samples than this in the two seconds are a hole, not a rest.
const REST_MIN_SAMPLES: usize = 100;

/// A frameset at rest: the set, the correction measured over the two seconds before it, the
/// number of samples that is over, and their spread as text.
type Rest = (FrameSet, RestCalib, usize, String);

static STOP: AtomicBool = AtomicBool::new(false);

extern "C" fn on_signal(_: libc::c_int) {
    STOP.store(true, Ordering::SeqCst);
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, clap::ValueEnum)]
pub enum Policy {
    /// Track the newest complete set; drop the ones that arrived while the tracker was busy.
    Newest,
    /// Track every set in order; a sender that outruns the tracker is held back.
    All,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, clap::ValueEnum)]
pub enum Start {
    /// Start on the first frameset that follows two seconds at rest - but while the rig lies
    /// still, wait, and start on the last frameset before it moves. The gyro bias and gravity
    /// are measured over the two seconds before the first frameset, and the start attitude is
    /// their mean. While the rig lies still there is no pose.
    Motion,
    /// Start on the first frameset that follows two seconds at rest, measured the same way,
    /// whether the rig then moves or not.
    Still,
    /// As the replay: the correction from the first two seconds of the IMU stream, the start
    /// attitude from the one sample at the first frameset.
    Replay,
}

pub struct LiveArgs {
    pub listen: Endpoint,
    pub out: Option<PathBuf>,
    pub calib: PathBuf,
    pub config: PathBuf,
    pub threads: usize,
    pub gpu: bool,
    pub policy: Policy,
    pub start: Start,
    pub warmup: bool,
    pub queue: usize,
    pub imu_lag_ns: i64,
    pub rest_gyro_std: f64,
    pub rest_accel_std: f64,
    pub move_gyro_std: f64,
    pub move_accel_std: f64,
    pub imu_wait_ms: u64,
    pub status_s: f64,
    pub once: bool,
}

pub struct Frame {
    pub cam: usize,
    pub t_ns: i64,
    pub width: usize,
    pub height: usize,
    pub data: Vec<u8>,
}

pub struct FrameSet {
    pub t_ns: i64,
    pub width: usize,
    pub height: usize,
    pub frames: Vec<Vec<u8>>,
    /// When the set's last frame arrived.
    pub recv: Instant,
}

struct Group {
    ref_t: i64,
    frames: Vec<Option<Frame>>,
    n: usize,
}

/// Frames of single cameras into framesets, by the replay's rule: one frame per camera, each
/// within 1 ms of camera 1's, stamped with the integer mean of their stamps.
pub struct Assembler {
    cams: usize,
    groups: VecDeque<Group>,
    last: Option<i64>,
    /// Sets that never got all their cameras.
    pub incomplete: u64,
    /// Frames that were refused: an unknown camera, a second frame of one camera at one
    /// instant, a size or stamp that does not fit its set, a frame older than the last set.
    pub refused: u64,
}

impl Assembler {
    pub fn new(cams: usize) -> Self {
        Self {
            cams,
            groups: VecDeque::new(),
            last: None,
            incomplete: 0,
            refused: 0,
        }
    }

    pub fn push(&mut self, f: Frame, recv: Instant) -> Option<FrameSet> {
        if f.cam >= self.cams || self.last.is_some_and(|l| f.t_ns <= l + SET_TOL_NS) {
            self.refused += 1;
            return None;
        }
        let gi = match self
            .groups
            .iter()
            .position(|g| (f.t_ns - g.ref_t).abs() <= SET_TOL_NS)
        {
            Some(i) => i,
            None => {
                if self.groups.len() >= MAX_GROUPS {
                    self.groups.pop_front();
                    self.incomplete += 1;
                }
                self.groups.push_back(Group {
                    ref_t: f.t_ns,
                    frames: (0..self.cams).map(|_| None).collect(),
                    n: 0,
                });
                self.groups.len() - 1
            }
        };
        let g = &mut self.groups[gi];
        let cam = f.cam;
        if g.frames[cam].is_some() {
            self.refused += 1;
            return None;
        }
        g.frames[cam] = Some(f);
        g.n += 1;
        if g.n < self.cams {
            return None;
        }
        // complete: it leaves, and so does every older set, which can no longer be tracked
        let g = self.groups.remove(gi)?;
        let before = self.groups.len();
        self.groups.retain(|o| o.ref_t > g.ref_t);
        self.incomplete += (before - self.groups.len()) as u64;
        let frames: Vec<Frame> = g.frames.into_iter().flatten().collect();
        let (t0, w, h) = (frames[0].t_ns, frames[0].width, frames[0].height);
        if frames
            .iter()
            .any(|f| (f.t_ns - t0).abs() > SET_TOL_NS || f.width != w || f.height != h)
        {
            self.refused += self.cams as u64;
            return None;
        }
        let sum: i64 = frames.iter().map(|f| f.t_ns).sum();
        let t_ns = sum.div_euclid(self.cams as i64);
        self.last = Some(t_ns);
        Some(FrameSet {
            t_ns,
            width: w,
            height: h,
            frames: frames.into_iter().map(|f| f.data).collect(),
            recv,
        })
    }
}

struct Inbox {
    /// (stamp as sent, accelerometer, gyro)
    imu: VecDeque<(i64, [f64; 3], [f64; 3])>,
    sets: VecDeque<FrameSet>,
    asm: Assembler,
    policy: Policy,
    cap: usize,
    /// Sets dropped because a newer one arrived before the tracker was free.
    behind: u64,
    imu_in: u64,
    frames_in: u64,
    sets_in: u64,
    /// Messages the senders counted but could not deliver (gaps in their sequence numbers).
    sender_drops: u64,
    sources: usize,
    ended: bool,
    last_imu: Option<Instant>,
    last_frame: Option<Instant>,
    subscribers: Vec<SyncSender<Arc<Vec<u8>>>>,
}

struct Shared {
    inbox: Mutex<Inbox>,
    work: Condvar,
    space: Condvar,
}

impl Shared {
    fn lock(&self) -> MutexGuard<'_, Inbox> {
        // a reader thread that panicked must not take the tracker down with it
        self.inbox.lock().unwrap_or_else(|e| e.into_inner())
    }
}

fn bad(msg: String) -> io::Error {
    io::Error::new(io::ErrorKind::InvalidData, msg)
}

fn serve(mut conn: Stream, sh: &Shared) -> io::Result<()> {
    let h = link::read_header(&mut conn)?;
    if h.kind != link::KIND_HELLO || h.len > 4096 {
        return Err(bad("the first message of a connection must be HELLO".into()));
    }
    let mut text = vec![0u8; h.len as usize];
    conn.read_exact(&mut text)?;
    let text = String::from_utf8_lossy(&text).into_owned();
    let name = link::hello_field(&text, "name").unwrap_or("?").to_string();
    if link::hello_field(&text, "role") == Some("subscriber") {
        let (tx, rx) = sync_channel::<Arc<Vec<u8>>>(64);
        sh.lock().subscribers.push(tx);
        eprintln!("link: subscriber {name} connected");
        while let Ok(msg) = rx.recv() {
            if conn.write_all(&msg).is_err() {
                break;
            }
        }
        eprintln!("link: subscriber {name} left");
        return Ok(());
    }
    eprintln!("link: source {name} connected");
    sh.lock().sources += 1;
    let r = source(&mut conn, sh);
    sh.lock().sources -= 1;
    sh.work.notify_all();
    match &r {
        Ok(()) => eprintln!("link: source {name} disconnected"),
        Err(e) => eprintln!("link: source {name} dropped: {e}"),
    }
    r
}

fn source(conn: &mut Stream, sh: &Shared) -> io::Result<()> {
    let mut expect: Option<u64> = None;
    loop {
        let h = match link::read_header(conn) {
            Ok(h) => h,
            Err(e) if e.kind() == io::ErrorKind::UnexpectedEof => return Ok(()),
            Err(e) => return Err(e),
        };
        let lost = expect.map_or(0, |e| h.seq.saturating_sub(e));
        expect = Some(h.seq + 1);
        match h.kind {
            link::KIND_IMU => {
                if h.len as usize != link::IMU_PAYLOAD {
                    return Err(bad(format!("IMU payload of {} bytes", h.len)));
                }
                let mut p = [0u8; link::IMU_PAYLOAD];
                conn.read_exact(&mut p)?;
                let (acc, gyr) = link::parse_imu(&p);
                let mut ib = sh.lock();
                ib.sender_drops += lost;
                ib.imu.push_back((h.t_ns, acc, gyr));
                ib.imu_in += 1;
                ib.last_imu = Some(Instant::now());
                drop(ib);
                sh.work.notify_one();
            }
            link::KIND_FRAME => {
                let mut wh = [0u8; 8];
                if h.len < 8 {
                    return Err(bad(format!("FRAME payload of {} bytes", h.len)));
                }
                conn.read_exact(&mut wh)?;
                let width = u32::from_le_bytes([wh[0], wh[1], wh[2], wh[3]]) as usize;
                let height = u32::from_le_bytes([wh[4], wh[5], wh[6], wh[7]]) as usize;
                if width.checked_mul(height) != Some(h.len as usize - 8) {
                    return Err(bad(format!(
                        "FRAME of {width}x{height} with {} bytes of pixels",
                        h.len - 8
                    )));
                }
                let mut data = vec![0u8; width * height];
                conn.read_exact(&mut data)?;
                let recv = Instant::now();
                let frame = Frame {
                    cam: (h.aux & 0xffff) as usize,
                    t_ns: h.t_ns,
                    width,
                    height,
                    data,
                };
                let mut ib = sh.lock();
                ib.sender_drops += lost;
                ib.frames_in += 1;
                ib.last_frame = Some(recv);
                if let Some(set) = ib.asm.push(frame, recv) {
                    ib.sets_in += 1;
                    match ib.policy {
                        Policy::Newest => {
                            // The tracker chooses among the sets that wait - the newest
                            // one the IMU covers - so they are kept, up to a few. Past
                            // that the tracker is behind, and the oldest gives way.
                            while ib.sets.len() >= ib.cap {
                                ib.sets.pop_front();
                                ib.behind += 1;
                            }
                        }
                        Policy::All => {
                            while ib.sets.len() >= ib.cap && !STOP.load(Ordering::Relaxed) {
                                ib = sh
                                    .space
                                    .wait_timeout(ib, Duration::from_millis(100))
                                    .unwrap_or_else(|e| e.into_inner())
                                    .0;
                            }
                        }
                    }
                    ib.sets.push_back(set);
                    drop(ib);
                    sh.work.notify_one();
                }
            }
            link::KIND_END => {
                let mut ib = sh.lock();
                ib.sender_drops += lost;
                ib.ended = true;
                drop(ib);
                sh.work.notify_one();
            }
            _ => {
                // a kind this version does not know: skip it
                io::copy(
                    &mut Read::take(&mut *conn, u64::from(h.len)),
                    &mut io::sink(),
                )?;
            }
        }
    }
}

/// The largest per-axis standard deviation of the rows.
fn max_std(rows: &[[f64; 3]]) -> f64 {
    let n = rows.len().max(1) as f64;
    let mut worst = 0.0f64;
    for k in 0..3 {
        let mean = rows.iter().map(|r| r[k]).sum::<f64>() / n;
        let var = rows.iter().map(|r| (r[k] - mean).powi(2)).sum::<f64>() / n;
        worst = worst.max(var.sqrt());
    }
    worst
}

fn pct(v: &mut [f64], p: f64) -> f64 {
    if v.is_empty() {
        return f64::NAN;
    }
    v.sort_by(|a, b| a.total_cmp(b));
    let k = (v.len() - 1) as f64 * p / 100.0;
    let lo = k.floor() as usize;
    let hi = (lo + 1).min(v.len() - 1);
    v[lo] + (v[hi] - v[lo]) * (k - lo as f64)
}

fn ms(d: Duration) -> f64 {
    d.as_secs_f64() * 1e3
}

#[derive(Default)]
struct Totals {
    tracked: u64,
    refused: u64,
    no_imu: u64,
    /// Sets inside a hole in the IMU stream: the samples around them are more than 20 ms away.
    imu_gap: u64,
    imu_refused: u64,
    /// Steps between IMU samples of more than 20 ms, and the longest step.
    imu_holes: u64,
    imu_max_step_ns: i64,
    /// Sets that arrived while the rest was being measured (newest policy: not tracked).
    at_rest: u64,
    track_ms: Vec<f64>,
    age_ms: Vec<f64>,
    wait_ms: Vec<f64>,
    first_t: Option<i64>,
    last_t: i64,
    first_pos: [f64; 3],
    last_pos: [f64; 3],
    path_m: f64,
}

pub fn run(a: &LiveArgs) -> Result<(), String> {
    let read =
        |p: &PathBuf| std::fs::read_to_string(p).map_err(|e| format!("{}: {e}", p.display()));
    let (calib_json, config_json) = (read(&a.calib)?, read(&a.config)?);
    if a.start == Start::Motion && a.move_gyro_std <= 0.0 && a.move_accel_std <= 0.0 {
        return Err(
            "--start motion with both --move limits at 0 has nothing to tell motion by and would never start: use --start still".into(),
        );
    }
    if a.warmup {
        // before anything listens: a source that connects finds a tracker that is ready
        match vio::warm_up(&calib_json, &config_json, a.threads, a.gpu) {
            Ok(took) => println!(
                "live: warm-up on synthetic framesets: {} ms",
                took.iter()
                    .map(|t| format!("{t:.0}"))
                    .collect::<Vec<_>>()
                    .join(", ")
            ),
            Err(e) => eprintln!("live: warm-up failed ({e}): the first frameset pays for it"),
        }
    }
    let mut vio = vio::Vio::new(&calib_json, &config_json, a.threads, a.gpu)?;
    let cams = vio.camera_count();
    let listener = Listener::bind(&a.listen).map_err(|e| format!("{}: {e}", a.listen))?;
    println!(
        "live: listening on {}; {} cameras, lane {}, policy {:?}, start {:?}",
        a.listen,
        cams,
        if vio.gpu() { "gpu" } else { "cpu" },
        a.policy,
        a.start
    );
    let shared = Arc::new(Shared {
        inbox: Mutex::new(Inbox {
            imu: VecDeque::new(),
            sets: VecDeque::new(),
            asm: Assembler::new(cams),
            policy: a.policy,
            cap: a.queue.max(1),
            behind: 0,
            imu_in: 0,
            frames_in: 0,
            sets_in: 0,
            sender_drops: 0,
            sources: 0,
            ended: false,
            last_imu: None,
            last_frame: None,
            subscribers: Vec::new(),
        }),
        work: Condvar::new(),
        space: Condvar::new(),
    });
    {
        let sh = Arc::clone(&shared);
        std::thread::spawn(move || {
            loop {
                match listener.accept() {
                    Ok(conn) => {
                        let sh = Arc::clone(&sh);
                        std::thread::spawn(move || {
                            if let Err(e) = serve(conn, &sh) {
                                if e.kind() != io::ErrorKind::UnexpectedEof {
                                    eprintln!("link: {e}");
                                }
                            }
                        });
                    }
                    Err(e) => {
                        eprintln!("link: accept: {e}");
                        std::thread::sleep(Duration::from_millis(200));
                    }
                }
            }
        });
    }
    // SAFETY: the handler only stores to an atomic, which is async-signal-safe.
    unsafe {
        let handler = on_signal as extern "C" fn(libc::c_int) as libc::sighandler_t;
        libc::signal(libc::SIGINT, handler);
        libc::signal(libc::SIGTERM, handler);
    }

    let mut csv = None;
    let mut sets_csv = None;
    if let Some(dir) = &a.out {
        std::fs::create_dir_all(dir).map_err(|e| format!("{}: {e}", dir.display()))?;
        let open = |name: &str, header: &str| -> Result<BufWriter<std::fs::File>, String> {
            let path = dir.join(name);
            let mut f = BufWriter::new(
                std::fs::File::create(&path).map_err(|e| format!("{}: {e}", path.display()))?,
            );
            writeln!(f, "{header}").map_err(|e| e.to_string())?;
            Ok(f)
        };
        csv = Some(open("slamrs_vio.csv", vio::CSV_HEADER)?);
        sets_csv = Some(open(
            "live_sets.csv",
            "t_ns,wait_ms,track_ms,age_ms,skipped,keyframe",
        )?);
    }

    // the rest window: samples as they arrive, until two seconds of them show the rig still
    let (mut rest_t, mut rest_acc, mut rest_gyr): (Vec<i64>, Vec<[f64; 3]>, Vec<[f64; 3]>) =
        (Vec::new(), Vec::new(), Vec::new());
    let mut calib: Option<RestCalib> = None;
    // --start still: the last seconds of samples as they came (stamp, accelerometer, gyro),
    // kept until a frameset finds two still seconds of them before it
    let mut raw: VecDeque<(i64, [f64; 3], [f64; 3])> = VecDeque::new();
    // --start motion: the last frameset of the rest so far - what the VIO starts on when the
    // rig moves
    let mut resting: Option<Rest> = None;
    // the core has not taken its start attitude yet, and is to take it from the rest's mean
    let mut level_start = a.start != Start::Replay;
    // corrected samples not yet pushed into the VIO: (stamp, gyro, accelerometer)
    let mut imu_q: VecDeque<(i64, [f64; 3], [f64; 3])> = VecDeque::new();
    let mut imu_last: Option<i64> = None;
    let mut imu_prev: Option<i64> = None;
    // sets taken from the inbox and not yet tracked
    let mut held: VecDeque<FrameSet> = VecDeque::new();
    let mut held_dropped = 0u64;
    let mut wait_since: Option<Instant> = None;
    let mut dropped_at_last_pose = 0u64;
    let mut tot = Totals::default();
    let mut pose_seq = 0u64;
    let t_start = Instant::now();
    let mut last_status = Instant::now();
    let mut status_mark = (0u64, 0u64, 0u64, 0u64); // sets_in, tracked, imu_in, dropped
    let mut last_complaint = Instant::now() - Duration::from_secs(60);
    let mut complain = |msg: String| {
        if last_complaint.elapsed() > Duration::from_secs(2) {
            eprintln!("live: {msg}");
            last_complaint = Instant::now();
        }
    };

    loop {
        // 1. what arrived
        let (new_imu, ended, sources, behind);
        {
            let mut ib = shared.lock();
            // nothing new, and nothing held that could be tracked without it
            let idle = held.is_empty() || wait_since.is_some() || calib.is_none();
            if idle && ib.imu.is_empty() && ib.sets.is_empty() && !STOP.load(Ordering::Relaxed) {
                ib = shared
                    .work
                    .wait_timeout(ib, Duration::from_millis(100))
                    .unwrap_or_else(|e| e.into_inner())
                    .0;
            }
            new_imu = ib.imu.drain(..).collect::<Vec<_>>();
            match a.policy {
                Policy::All => {
                    if calib.is_none() {
                        held.extend(ib.sets.drain(..));
                    } else if held.is_empty() {
                        held.extend(ib.sets.pop_front());
                    }
                    shared.space.notify_all();
                }
                Policy::Newest => {
                    if !ib.sets.is_empty() {
                        if calib.is_none() && a.start == Start::Replay {
                            // nothing is tracked before the rest is known: the newest set waits
                            tot.at_rest += (held.len() + ib.sets.len() - 1) as u64;
                            held.clear();
                            held.extend(ib.sets.pop_back());
                            ib.sets.clear();
                        } else {
                            // All of them join the sets held, and step 3 takes the newest one
                            // the IMU covers. Taking the newest one here would do while the IMU
                            // runs ahead of the frames. When it arrives after them, the newest
                            // set is the one whose samples are still missing, and a set that
                            // could be tracked now would be dropped for it.
                            held.extend(ib.sets.drain(..));
                        }
                        while calib.is_none() && held.len() > a.queue.max(1) {
                            held.pop_front(); // before the start: counted, not complained about
                            tot.at_rest += 1;
                        }
                    }
                }
            }
            ended = ib.ended && ib.sets.is_empty() && ib.imu.is_empty();
            sources = ib.sources;
            behind = ib.behind;
        }

        // 2. the IMU: the lag, then the rest correction once it is known
        for (t_sent, acc, gyr) in new_imu {
            let t = t_sent - a.imu_lag_ns;
            if let Some(step) = imu_prev.map(|p| t - p) {
                tot.imu_max_step_ns = tot.imu_max_step_ns.max(step);
                if step > IMU_AHEAD_NS {
                    tot.imu_holes += 1;
                }
            }
            imu_prev = Some(t);
            if let Some(rest) = calib {
                if imu_last.is_none_or(|p| t > p) {
                    imu_q.push_back((t, rest.gyr(&gyr), rest.acc(&acc)));
                    imu_last = Some(t);
                } else {
                    tot.imu_refused += 1;
                }
                continue;
            }
            if a.start != Start::Replay {
                if raw.back().is_none_or(|s| t > s.0) {
                    raw.push_back((t, acc, gyr));
                    while raw
                        .front()
                        .is_some_and(|s| s.0 < t - REST_NS - REST_SPARE_NS)
                    {
                        raw.pop_front();
                    }
                } else {
                    tot.imu_refused += 1;
                }
                continue;
            }
            rest_t.push(t);
            rest_acc.push(acc);
            rest_gyr.push(gyr);
            if t < rest_t[0] + REST_NS {
                continue;
            }
            let n_rest = rest_t.len() - 1;
            let (gs, as_) = (max_std(&rest_gyr[..n_rest]), max_std(&rest_acc[..n_rest]));
            if (a.rest_gyro_std > 0.0 && gs > a.rest_gyro_std)
                || (a.rest_accel_std > 0.0 && as_ > a.rest_accel_std)
            {
                let what = format!(
                    "the rig moved in its first {:.0} s (gyro std {gs:.3} rad/s, limit {}; accel std {as_:.2} m/s2, limit {})",
                    REST_NS as f64 * 1e-9,
                    a.rest_gyro_std,
                    a.rest_accel_std
                );
                if a.policy == Policy::All {
                    // every set is owed a pose, and none can be given one from a wrong start
                    return Err(format!(
                        "{what}; the replay does not check this: pass --rest-gyro-std 0 --rest-accel-std 0 to accept it"
                    ));
                }
                eprintln!("live: {what}: hold it still to start");
                rest_t.clear();
                rest_acc.clear();
                rest_gyr.clear();
                continue;
            }
            let rest = RestCalib::from_rest(&rest_acc, &rest_gyr, n_rest);
            println!(
                "live: rest over {n_rest} samples: gyro bias [{:.5} {:.5} {:.5}] rad/s, |a| {:.3} m/s2 (gyro std {gs:.4}, accel std {as_:.3})",
                rest.g0[0], rest.g0[1], rest.g0[2], rest.a0_norm
            );
            for i in 0..rest_t.len() {
                if imu_last.is_none_or(|p| rest_t[i] > p) {
                    imu_q.push_back((rest_t[i], rest.gyr(&rest_gyr[i]), rest.acc(&rest_acc[i])));
                    imu_last = Some(rest_t[i]);
                } else {
                    tot.imu_refused += 1;
                }
            }
            calib = Some(rest);
        }

        // 3a. the start (--start still, --start motion): on a frameset with two still
        // seconds before it
        while calib.is_none() && a.start != Start::Replay {
            // decide on a set once the IMU has passed it: all there is before it has arrived
            let passed = |t: i64| raw.back().is_some_and(|s| s.0 > t);
            let pick = if a.start == Start::Still && a.policy == Policy::Newest {
                held.iter().rposition(|s| passed(s.t_ns))
            } else {
                // in order: every set is owed a pose (all), or may be the one the rig starts
                // to move after (motion)
                held.front().filter(|s| passed(s.t_ns)).map(|_| 0)
            };
            let Some(i) = pick else { break };
            tot.at_rest += i as u64;
            held.drain(..i);
            let Some(set) = held.pop_front() else { break };
            let t = set.t_ns;
            let from = t - REST_NS;
            let (w_acc, w_gyr): (Vec<[f64; 3]>, Vec<[f64; 3]>) = raw
                .iter()
                .filter(|s| s.0 >= from && s.0 < t)
                .map(|s| (s.1, s.2))
                .unzip();
            // the samples reach back the two seconds, and are not a handful around a hole
            let reaches = raw.front().is_some_and(|s| s.0 <= from + IMU_AHEAD_NS)
                && w_acc.len() >= REST_MIN_SAMPLES;
            let (gs, as_) = (max_std(&w_gyr), max_std(&w_acc));
            let over = |g: f64, acc: f64| (g > 0.0 && gs > g) || (acc > 0.0 && as_ > acc);
            let spread = format!("gyro std {gs:.4}, accel std {as_:.3}");
            let secs = REST_NS as f64 * 1e-9;
            // what the VIO starts on, if this set settles it: the set, its rest, how many
            // samples that is over and how much they spread
            let mut start_on: Option<Rest> = None;
            if !reaches || (a.start == Start::Still && over(a.rest_gyro_std, a.rest_accel_std)) {
                let what = if reaches {
                    format!(
                        "the rig moved in the {secs:.0} s before the frameset at {t} ns ({spread}; limits {} rad/s, {} m/s2)",
                        a.rest_gyro_std, a.rest_accel_std
                    )
                } else {
                    format!("less than {secs:.0} s of IMU samples before the frameset at {t} ns")
                };
                if a.policy == Policy::All && a.start == Start::Still {
                    return Err(format!(
                        "{what}: every set is owed a pose and this one cannot start the VIO; --start replay starts as the replay does"
                    ));
                }
                if reaches {
                    complain(format!("{what}: hold it still to start"));
                }
                tot.at_rest += 1;
            } else if a.start == Start::Still {
                let rest = RestCalib::from_rest(&w_acc, &w_gyr, w_acc.len());
                start_on = Some((set, rest, w_acc.len(), spread));
            } else {
                // --start motion. A rest that ended more than a second ago is not the
                // instant before this set any more.
                if resting
                    .as_ref()
                    .is_some_and(|r| r.0.t_ns < t - REST_SPARE_NS)
                {
                    resting = None;
                    tot.at_rest += 1;
                }
                let rest = RestCalib::from_rest(&w_acc, &w_gyr, w_acc.len());
                if !over(a.move_gyro_std, a.move_accel_std) {
                    // lying still: this set is now the last one of the rest
                    if resting.replace((set, rest, w_acc.len(), spread)).is_some() {
                        tot.at_rest += 1;
                    }
                } else if let Some(last) = resting.take() {
                    println!(
                        "live: the rig moves ({spread} before the frameset at {t} ns; it lies still below {} rad/s, {} m/s2): starting on the last frameset of its rest",
                        a.move_gyro_std, a.move_accel_std
                    );
                    held.push_front(set);
                    start_on = Some(last);
                } else if !over(a.rest_gyro_std, a.rest_accel_std) {
                    // In a hand, say: at rest, and not lying still. A hand's tremor is motion
                    // the cameras see, so there is nothing to wait for.
                    println!(
                        "live: the rig is at rest and does not lie still ({spread}; it lies still below {} rad/s, {} m/s2): starting now",
                        a.move_gyro_std, a.move_accel_std
                    );
                    start_on = Some((set, rest, w_acc.len(), spread));
                } else {
                    complain(format!(
                        "the rig is moving and has not been at rest yet ({spread}; limits {} rad/s, {} m/s2): hold it still for {secs:.0} s to start",
                        a.rest_gyro_std, a.rest_accel_std
                    ));
                    tot.at_rest += 1;
                }
            }
            if let Some((set, rest, n, spread)) = start_on {
                let from = set.t_ns - REST_NS;
                println!(
                    "live: rest over {n} samples before the first frameset: gyro bias [{:.5} {:.5} {:.5}] rad/s, |a| {:.3} m/s2 ({spread})",
                    rest.g0[0], rest.g0[1], rest.g0[2], rest.a0_norm
                );
                for s in raw.drain(..).filter(|s| s.0 >= from) {
                    imu_q.push_back((s.0, rest.gyr(&s.2), rest.acc(&s.1)));
                    imu_last = Some(s.0);
                }
                held.push_front(set);
                calib = Some(rest);
            }
        }

        // 3. track what is held
        while let Some(rest) = calib {
            // not before the first pose of a chosen start: that set is the one the rest was
            // measured before, and with --start motion the last one before the rig moved
            if a.policy == Policy::Newest && (tot.tracked > 0 || a.start == Start::Replay) {
                // the newest set the IMU covers goes next; what is older than it is dropped
                let last = vio.last_imu_t_ns();
                let trackable = |t: i64| {
                    last.is_some_and(|p| p > t)
                        || imu_q.iter().any(|s| s.0 > t && s.0 < t + IMU_AHEAD_NS)
                };
                if let Some(i) = held.iter().rposition(|s| trackable(s.t_ns)) {
                    for old in held.drain(..i) {
                        if trackable(old.t_ns) {
                            held_dropped += 1;
                        } else {
                            tot.imu_gap += 1; // the IMU has passed it and left a hole there
                        }
                    }
                    if i > 0 {
                        wait_since = None;
                    }
                }
            }
            let Some(t) = held.front().map(|s| s.t_ns) else {
                break;
            };
            while imu_q.front().is_some_and(|s| s.0 < t + IMU_AHEAD_NS) {
                if let Some((ti, g, acc)) = imu_q.pop_front() {
                    // The core takes its start attitude from the first sample at or after its
                    // first frameset, and that one sample is off the rest direction by its
                    // noise: 0.03 m/s2 typical on this rig, up to 0.3 measured on the bench,
                    // which is a rig that seems to accelerate by as much. It gets the mean.
                    let acc = if level_start && ti >= t {
                        level_start = false;
                        rest.level()
                    } else {
                        acc
                    };
                    if let Err(e) = vio.push_imu(ti, g, acc) {
                        tot.imu_refused += 1;
                        complain(format!("IMU sample refused: {e}"));
                    }
                }
            }
            let mut need_imu = vio.last_imu_t_ns().is_none_or(|p| p <= t);
            let mut result = None;
            if !need_imu {
                let Some(set) = held.pop_front() else { break };
                let started = Instant::now();
                match vio.track(t, &set.frames, set.width, set.height) {
                    Ok(r) if r.status == slam_rs::VioStatus::NeedMoreImu => {
                        held.push_front(set);
                        need_imu = true;
                    }
                    Ok(r) => result = Some((set, started, r)),
                    Err(e) => {
                        tot.refused += 1;
                        level_start = tot.tracked == 0 && a.start != Start::Replay;
                        complain(format!(
                            "frameset at {t} ns ({}x{}) refused: {e}",
                            set.width, set.height
                        ));
                    }
                }
            }
            if need_imu {
                // A sample past the 20 ms mark is already here, so none before it is still to
                // come: the IMU has a hole where this set is. The replay does not track such a
                // set either (its row there has status 0), so neither does this.
                if imu_q.is_empty() {
                    let since = *wait_since.get_or_insert_with(Instant::now);
                    // more sets wait for their samples than may: the oldest gives way
                    let crowded = a.policy == Policy::Newest && held.len() > a.queue.max(1);
                    if !crowded && since.elapsed() < Duration::from_millis(a.imu_wait_ms) {
                        break; // the samples that cover this set are still on their way
                    }
                    tot.no_imu += 1;
                    complain(if crowded {
                        format!(
                            "{} framesets wait for IMU samples that do not arrive: oldest dropped",
                            a.queue.max(1)
                        )
                    } else {
                        format!(
                            "no IMU sample past the frameset at {t} ns after {} ms: set dropped",
                            a.imu_wait_ms
                        )
                    });
                } else {
                    tot.imu_gap += 1;
                }
                held.pop_front();
                wait_since = None;
                // the core has not started: the next set's first sample is its start again
                level_start = tot.tracked == 0 && a.start != Start::Replay;
                continue;
            }
            wait_since = None;
            let Some((set, started, r)) = result else {
                continue;
            };
            let done = Instant::now();
            let track_ms = ms(done - started);
            let (nobs, nlm, est_ms, keyframe) = vio.frame_counts().unwrap_or((0, 0, 0.0, false));
            let (wait_ms, age_ms) = (ms(started - set.recv), ms(done - set.recv));
            let dropped = behind + held_dropped + tot.no_imu + tot.imu_gap + tot.refused;
            let skipped = dropped - dropped_at_last_pose;
            dropped_at_last_pose = dropped;
            if let Some(f) = csv.as_mut() {
                let row = vio::csv_row(t, &r, nobs, nlm, track_ms, vio.frontend_ms(), est_ms);
                writeln!(f, "{row}").map_err(|e| e.to_string())?;
            }
            if let Some(f) = sets_csv.as_mut() {
                writeln!(
                    f,
                    "{t},{wait_ms:.3},{track_ms:.3},{age_ms:.3},{skipped},{}",
                    u8::from(keyframe)
                )
                .map_err(|e| e.to_string())?;
            }
            let pose = link::Pose {
                t_ns: t,
                status: vio::status_int(r.status) as u32,
                skipped: skipped as u32,
                world_from_rig: r.world_from_rig,
                velocity: r.velocity,
                accel_bias: r.accel_bias,
                gyro_bias: r.gyro_bias,
                num_obs: nobs as u32,
                num_landmarks: nlm as u32,
                track_ms: track_ms as f32,
                age_ms: age_ms as f32,
            };
            pose_seq += 1;
            let msg = Arc::new(pose.encode(pose_seq));
            {
                let mut ib = shared.lock();
                ib.subscribers.retain(|s| {
                    !matches!(
                        s.try_send(Arc::clone(&msg)),
                        Err(TrySendError::Disconnected(_))
                    )
                });
            }
            let p = [
                r.world_from_rig[0],
                r.world_from_rig[1],
                r.world_from_rig[2],
            ];
            if tot.first_t.is_none() {
                tot.first_t = Some(t);
                tot.first_pos = p;
            } else {
                tot.path_m += dist(&p, &tot.last_pos);
            }
            tot.last_t = t;
            tot.last_pos = p;
            tot.tracked += 1;
            level_start = false;
            tot.track_ms.push(track_ms);
            tot.age_ms.push(age_ms);
            tot.wait_ms.push(wait_ms);
            if a.policy == Policy::Newest {
                break; // a newer set may have arrived meanwhile
            }
        }

        // 4. say how it is going
        if a.status_s > 0.0 && last_status.elapsed().as_secs_f64() >= a.status_s {
            let dt = last_status.elapsed().as_secs_f64();
            last_status = Instant::now();
            let (sets_in, imu_in, frame_age, imu_age, asm_incomplete, asm_refused, sender_drops);
            {
                let ib = shared.lock();
                sets_in = ib.sets_in;
                imu_in = ib.imu_in;
                frame_age = ib.last_frame.map(|t| t.elapsed().as_secs_f64());
                imu_age = ib.last_imu.map(|t| t.elapsed().as_secs_f64());
                asm_incomplete = ib.asm.incomplete;
                asm_refused = ib.asm.refused;
                sender_drops = ib.sender_drops;
            }
            let dropped = behind + held_dropped + tot.no_imu + tot.imu_gap + tot.refused;
            let rate = |now: u64, then: u64| (now - then) as f64 / dt;
            let n = tot.track_ms.len();
            let recent = |v: &[f64]| {
                let mut w: Vec<f64> = v[n.saturating_sub(200)..].to_vec();
                (pct(&mut w, 50.0), pct(&mut w, 95.0))
            };
            let (tm, _) = recent(&tot.track_ms);
            let (am, a95) = recent(&tot.age_ms);
            let state = if sources == 0 {
                "no source connected".to_string()
            } else if imu_age.is_none_or(|s| s > 1.0) {
                "no IMU samples arriving".to_string()
            } else if frame_age.is_none_or(|s| s > 1.0) {
                "no camera frames arriving".to_string()
            } else if calib.is_none() && resting.is_some() {
                "the rig lies still: the VIO starts when it moves".to_string()
            } else if calib.is_none() {
                "measuring the rest: keep the rig still".to_string()
            } else {
                format!(
                    "pos [{:.3} {:.3} {:.3}]",
                    tot.last_pos[0], tot.last_pos[1], tot.last_pos[2]
                )
            };
            let timing = if n == 0 {
                String::new() // nothing is tracked yet
            } else {
                format!("track {tm:.0} ms  age {am:.0} / {a95:.0} ms  ")
            };
            println!(
                "live {:6.1} s  sets {:.1}/s  tracked {:.1}/s  dropped {:.1}/s  imu {:.0}/s  {timing}{state}{}",
                t_start.elapsed().as_secs_f64(),
                rate(sets_in, status_mark.0),
                rate(tot.tracked, status_mark.1),
                rate(dropped, status_mark.3),
                rate(imu_in, status_mark.2),
                if asm_incomplete + asm_refused + sender_drops + tot.imu_refused + tot.imu_holes > 0
                {
                    format!(
                        "  [incomplete sets {asm_incomplete}, frames refused {asm_refused}, lost at the senders {sender_drops}, IMU refused {}, IMU holes {} (longest step {:.0} ms)]",
                        tot.imu_refused,
                        tot.imu_holes,
                        tot.imu_max_step_ns as f64 * 1e-6
                    )
                } else {
                    String::new()
                }
            );
            status_mark = (sets_in, tot.tracked, imu_in, dropped);
            if let Some(f) = csv.as_mut() {
                f.flush().map_err(|e| e.to_string())?;
            }
        }

        if STOP.load(Ordering::Relaxed) {
            break;
        }
        if a.once && ended && sources == 0 && held.is_empty() {
            break;
        }
        if a.once && ended && sources == 0 && calib.is_none() {
            return Err(if resting.is_some() {
                "the source ended while the rig lay still: --start motion waits for it to move, --start still does not".into()
            } else {
                "the source ended before the rig had been at rest for two seconds".into()
            });
        }
    }

    for f in [csv.as_mut(), sets_csv.as_mut()].into_iter().flatten() {
        f.flush().map_err(|e| e.to_string())?;
    }
    let (sets_in, behind, incomplete, refused_frames, sender_drops, imu_in) = {
        let ib = shared.lock();
        (
            ib.sets_in,
            ib.behind,
            ib.asm.incomplete,
            ib.asm.refused,
            ib.sender_drops,
            ib.imu_in,
        )
    };
    // a rest that did not end: its last frameset was held back as the start and never was one
    if calib.is_none() && resting.is_some() {
        tot.at_rest += 1;
    }
    let span_s = tot
        .first_t
        .map_or(0.0, |t0| (tot.last_t - t0) as f64 * 1e-9);
    let offered = sets_in - tot.at_rest;
    let used = if offered > 0 {
        100.0 * tot.tracked as f64 / offered as f64
    } else {
        0.0
    };
    let rate = if span_s > 0.0 {
        (tot.tracked.max(1) - 1) as f64 / span_s
    } else {
        0.0
    };
    let summary = format!(
        "{{\n \"sets_received\": {sets_in},\n \"sets_during_rest\": {},\n \"sets_tracked\": {},\n \"used_percent\": {used:.2},\n \"tracked_hz\": {rate:.3},\n \"dropped_behind\": {},\n \"dropped_no_imu\": {},\n \"dropped_imu_gap\": {},\n \"refused_by_vio\": {},\n \"incomplete_sets\": {incomplete},\n \"frames_refused\": {refused_frames},\n \"lost_at_senders\": {sender_drops},\n \"imu_samples\": {imu_in},\n \"imu_refused\": {},\n \"imu_holes\": {},\n \"imu_max_step_ms\": {:.3},\n \"track_ms\": [{}, {}, {}],\n \"age_ms\": [{}, {}, {}],\n \"wait_ms\": [{}, {}, {}],\n \"span_s\": {span_s:.3},\n \"path_m\": {:.4},\n \"first_to_last_m\": {:.4}\n}}\n",
        tot.at_rest,
        tot.tracked,
        behind + held_dropped,
        tot.no_imu,
        tot.imu_gap,
        tot.refused,
        tot.imu_refused,
        tot.imu_holes,
        tot.imu_max_step_ns as f64 * 1e-6,
        jnum(pct(&mut tot.track_ms, 50.0)),
        jnum(mean(&tot.track_ms)),
        jnum(pct(&mut tot.track_ms, 95.0)),
        jnum(pct(&mut tot.age_ms, 50.0)),
        jnum(mean(&tot.age_ms)),
        jnum(pct(&mut tot.age_ms, 95.0)),
        jnum(pct(&mut tot.wait_ms, 50.0)),
        jnum(mean(&tot.wait_ms)),
        jnum(pct(&mut tot.wait_ms, 95.0)),
        tot.path_m,
        dist(&tot.first_pos, &tot.last_pos),
    );
    if let Some(dir) = &a.out {
        let path = dir.join("live_summary.json");
        std::fs::write(&path, &summary).map_err(|e| format!("{}: {e}", path.display()))?;
    }
    if tot.tracked == 0 {
        println!(
            "live: 0 of {offered} sets tracked; {sets_in} received, {} of them before a start; dropped behind {}, in IMU gaps {}, no IMU {}, refused {}",
            tot.at_rest,
            behind + held_dropped,
            tot.imu_gap,
            tot.no_imu,
            tot.refused,
        );
    } else {
        println!(
            "live: {} of {offered} sets tracked ({used:.1} %, {rate:.1} Hz over {span_s:.1} s); dropped behind {}, in IMU gaps {}, no IMU {}, refused {}; track median {:.1} ms p95 {:.1}; pose age median {:.1} ms p95 {:.1}; path {:.2} m, first-to-last {:.3} m",
            tot.tracked,
            behind + held_dropped,
            tot.imu_gap,
            tot.no_imu,
            tot.refused,
            pct(&mut tot.track_ms, 50.0),
            pct(&mut tot.track_ms, 95.0),
            pct(&mut tot.age_ms, 50.0),
            pct(&mut tot.age_ms, 95.0),
            tot.path_m,
            dist(&tot.first_pos, &tot.last_pos),
        );
    }
    if calib.is_none() {
        println!(
            "live: the VIO did not start: {}",
            if resting.is_some() {
                "the rig lay still to the end (--start motion waits for it to move, --start still does not)"
            } else if sets_in == 0 {
                "no frameset arrived"
            } else {
                "no frameset followed two seconds at rest"
            }
        );
    }
    Ok(())
}

/// A number for the summary file, which is JSON: `null` where nothing was measured.
fn jnum(v: f64) -> String {
    if v.is_finite() {
        format!("{v:.3}")
    } else {
        "null".into()
    }
}

fn mean(v: &[f64]) -> f64 {
    if v.is_empty() {
        return f64::NAN;
    }
    v.iter().sum::<f64>() / v.len() as f64
}

fn dist(a: &[f64; 3], b: &[f64; 3]) -> f64 {
    ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt()
}

/// `slamrs-lc watch`: subscribe to a running `live` and print its poses.
pub fn watch(endpoint: &Endpoint, max: usize) -> Result<(), String> {
    let mut conn = Stream::connect_retry(endpoint, Duration::from_secs(10))
        .map_err(|e| format!("{endpoint}: {e}"))?;
    link::write_hello(&mut conn, "subscriber", "watch", "local").map_err(|e| e.to_string())?;
    println!("t_ns,status,tx,ty,tz,qx,qy,qz,qw,track_ms,age_ms,skipped,num_landmarks");
    let mut n = 0usize;
    loop {
        let h = match link::read_header(&mut conn) {
            Ok(h) => h,
            Err(e) if e.kind() == io::ErrorKind::UnexpectedEof => return Ok(()),
            Err(e) => return Err(e.to_string()),
        };
        if h.kind != link::KIND_POSE || h.len as usize != link::POSE_PAYLOAD {
            io::copy(
                &mut Read::take(&mut conn, u64::from(h.len)),
                &mut io::sink(),
            )
            .map_err(|e| e.to_string())?;
            continue;
        }
        let mut p = [0u8; link::POSE_PAYLOAD];
        conn.read_exact(&mut p).map_err(|e| e.to_string())?;
        let q = link::Pose::decode(h.t_ns, &p);
        let w = q.world_from_rig;
        println!(
            "{},{},{:.4},{:.4},{:.4},{:.5},{:.5},{:.5},{:.5},{:.1},{:.1},{},{}",
            q.t_ns,
            q.status,
            w[0],
            w[1],
            w[2],
            w[3],
            w[4],
            w[5],
            w[6],
            q.track_ms,
            q.age_ms,
            q.skipped,
            q.num_landmarks
        );
        n += 1;
        if max > 0 && n >= max {
            return Ok(());
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn frame(cam: usize, t_ns: i64) -> Frame {
        Frame {
            cam,
            t_ns,
            width: 4,
            height: 2,
            data: vec![cam as u8; 8],
        }
    }

    #[test]
    fn a_set_is_one_frame_per_camera_at_one_instant() {
        let mut a = Assembler::new(4);
        let now = Instant::now();
        // the cameras arrive in any order; the stamp is the integer mean, as in the replay
        assert!(a.push(frame(2, 1_000_000_002), now).is_none());
        assert!(a.push(frame(0, 1_000_000_000), now).is_none());
        assert!(a.push(frame(3, 1_000_000_003), now).is_none());
        let s = a.push(frame(1, 1_000_000_001), now).unwrap();
        assert_eq!(s.t_ns, (4_000_000_006i64).div_euclid(4));
        assert_eq!(
            s.frames.iter().map(|f| f[0]).collect::<Vec<_>>(),
            [0, 1, 2, 3]
        );
        assert_eq!((a.incomplete, a.refused), (0, 0));
    }

    #[test]
    fn a_set_that_lost_a_camera_is_dropped_when_the_next_one_completes() {
        let mut a = Assembler::new(4);
        let now = Instant::now();
        for cam in [0, 1, 3] {
            assert!(a.push(frame(cam, 1_000_000_000), now).is_none());
        }
        for cam in 0..3 {
            assert!(a.push(frame(cam, 1_050_000_000), now).is_none());
        }
        let s = a.push(frame(3, 1_050_000_000), now).unwrap();
        assert_eq!(s.t_ns, 1_050_000_000);
        assert_eq!(a.incomplete, 1);
        // the straggler of the dropped set is older than what was emitted
        assert!(a.push(frame(2, 1_000_000_000), now).is_none());
        assert_eq!(a.refused, 1);
    }

    #[test]
    fn frames_that_do_not_fit_are_refused() {
        let mut a = Assembler::new(2);
        let now = Instant::now();
        assert!(a.push(frame(5, 1_000_000_000), now).is_none()); // no such camera
        assert!(a.push(frame(0, 1_000_000_000), now).is_none());
        assert!(a.push(frame(0, 1_000_000_010), now).is_none()); // camera 0 twice at one instant
        assert_eq!(a.refused, 2);
        let mut odd = frame(1, 1_000_000_000);
        odd.width = 2;
        odd.data.truncate(4);
        assert!(a.push(odd, now).is_none()); // another size than camera 0
        assert_eq!(a.refused, 4);
        // 1.5 ms apart is two instants, not one
        assert!(a.push(frame(0, 2_000_000_000), now).is_none());
        assert!(a.push(frame(1, 2_001_500_000), now).is_none());
        assert_eq!(a.groups.len(), 2);
    }

    #[test]
    fn the_rest_statistics_see_motion() {
        let still: Vec<[f64; 3]> = (0..400)
            .map(|i| [0.02 + 0.001 * f64::from(i % 3), -0.01, 0.0])
            .collect();
        assert!(max_std(&still) < 0.002);
        let moving: Vec<[f64; 3]> = (0..400)
            .map(|i| [0.3 * (f64::from(i) * 0.05).sin(), 0.0, 0.0])
            .collect();
        assert!(max_std(&moving) > 0.15);
        let mut v = vec![4.0, 1.0, 3.0, 2.0];
        assert_eq!(pct(&mut v, 50.0), 2.5);
        assert_eq!(pct(&mut v, 100.0), 4.0);
    }
}
