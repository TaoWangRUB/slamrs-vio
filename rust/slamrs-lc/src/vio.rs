//! The slam-rs VIO behind the same calls run_slamrs.py makes through the PyO3 core, and the two
//! read-outs the backend lives on: the window snapshot and the frontend's keypoints.
use slam_rs::calib::Calibration;
use slam_rs::config::VioConfig;
use slam_rs::frontend::flow::FrontendOptions;
use slam_rs::{Backend, ImageView, VioError, VioResult, VioStatus};

/// The estimator's window, landmarks and last-frame statistics, as the Python `VioSnapshot`
/// flattens them: the 15-dof states then the pose-only blocks, each oldest first.
#[derive(Debug, Clone)]
#[allow(dead_code)]
pub struct Snapshot {
    pub t_ns: i64,
    pub window_t_ns: Vec<i64>,
    /// `[tx, ty, tz, qx, qy, qz, qw]` per window frame.
    pub window_poses: Vec<[f64; 7]>,
    pub window_keyframe: Vec<bool>,
    pub kf_ids: Vec<i64>,
    pub marginalized: Vec<i64>,
    pub landmark_ids: Vec<i64>,
    pub landmark_hosts: Vec<i64>,
    pub landmark_positions: Vec<[f64; 3]>,
    pub num_observations: usize,
    /// The estimator's `measure` phase, milliseconds (the Python csv's `est_ms`).
    pub est_ms: f64,
}

/// The frontend's keypoints on the last accepted frameset: ids and pixel positions per camera.
#[derive(Debug, Clone)]
pub struct FlowObs {
    pub t_ns: i64,
    pub cams: Vec<(Vec<i64>, Vec<[f64; 2]>)>,
}

pub struct Vio {
    inner: slam_rs::Vio<f32>,
}

#[allow(dead_code)]
impl Vio {
    pub fn new(
        calib_json: &str,
        config_json: &str,
        threads: usize,
        gpu: bool,
    ) -> Result<Self, String> {
        let calibration: Calibration<f64> =
            Calibration::from_json_str(calib_json).map_err(|e| e.to_string())?;
        let config: VioConfig = VioConfig::from_json_str(config_json).map_err(|e| e.to_string())?;
        let defaults = FrontendOptions::default();
        let options = FrontendOptions {
            threads,
            max_keypoints: defaults.max_keypoints,
        };
        let backend = if gpu { Backend::Gpu } else { Backend::Cpu };
        let inner = slam_rs::Vio::with_backend(config, calibration, options, backend)
            .map_err(|e| e.to_string())?;
        Ok(Self { inner })
    }

    pub fn gpu(&self) -> bool {
        self.inner.backend() == Backend::Gpu
    }

    pub fn camera_count(&self) -> usize {
        self.inner.frontend().camera_count()
    }

    /// All or nothing, as the Python boundary: the batch is checked before any sample is pushed.
    pub fn push_imu_batch(
        &mut self,
        t: &[i64],
        gyr: &[[f64; 3]],
        acc: &[[f64; 3]],
    ) -> Result<(), VioError> {
        let mut previous = self.inner.last_imu_t_ns();
        for i in 0..t.len() {
            slam_rs::check_imu_sample(t[i], &gyr[i], &acc[i], previous)?;
            previous = Some(t[i]);
        }
        for i in 0..t.len() {
            self.inner.push_imu(t[i], gyr[i], acc[i])?;
        }
        Ok(())
    }

    /// One sample, checked by the core as it is pushed.
    pub fn push_imu(&mut self, t_ns: i64, gyr: [f64; 3], acc: [f64; 3]) -> Result<(), VioError> {
        self.inner.push_imu(t_ns, gyr, acc)
    }

    /// The stamp of the newest IMU sample the core holds.
    pub fn last_imu_t_ns(&self) -> Option<i64> {
        self.inner.last_imu_t_ns()
    }

    /// Of the last tracked frameset: observations, landmarks, the estimator's `measure` phase in
    /// milliseconds, and whether it became a keyframe. The snapshot's numbers without building one.
    pub fn frame_counts(&self) -> Option<(usize, usize, f64, bool)> {
        let s = self.inner.last_stats()?;
        Some((
            s.num_observations,
            s.num_landmarks,
            s.timings.measure_ns as f64 / 1e6,
            s.took_keyframe,
        ))
    }

    pub fn track(
        &mut self,
        t_ns: i64,
        frames: &[Vec<u8>],
        width: usize,
        height: usize,
    ) -> Result<VioResult, VioError> {
        let views: Vec<ImageView<'_>> = frames
            .iter()
            .map(|f| ImageView {
                width,
                height,
                stride: width,
                data: f,
            })
            .collect();
        self.inner.track(t_ns, &views)
    }

    /// Milliseconds the frontend spent on the last frameset (the Python csv's `fe_ms`).
    /// Per-stage frontend time of the last frameset, ms: pyramid, detect, track, stereo, imu.
    pub fn frontend_breakdown_ms(&self) -> [f64; 5] {
        let t = self.inner.frontend_timings();
        [t.pyramid_ns, t.detect_ns, t.track_ns, t.stereo_ns, t.imu_ns].map(|n| n as f64 * 1e-6)
    }

    /// The GPU lane's host-side seam counters on this thread: (calls, ms) for kernel launches,
    /// uploads, tracker downloads and detector downloads. Zero on the CPU lane.
    #[cfg(feature = "gpu-wgpu")]
    pub fn seam() -> [(u64, f64); 4] {
        let s = slam_rs::gpu::seam::snapshot();
        [s.launch, s.upload, s.read_track, s.read_detect].map(|m| (m.calls, m.nanos as f64 * 1e-6))
    }

    /// The CPU-only build has no GPU module in slam-rs, so there is nothing to count.
    #[cfg(not(feature = "gpu-wgpu"))]
    pub fn seam() -> [(u64, f64); 4] {
        [(0, 0.0); 4]
    }

    pub fn frontend_ms(&self) -> f64 {
        let t = self.inner.frontend_timings();
        (t.pyramid_ns + t.detect_ns + t.track_ns + t.stereo_ns + t.imu_ns) as f64 / 1e6
    }

    pub fn snapshot(&self) -> Option<Snapshot> {
        let stats = self.inner.last_stats()?;
        let w = self.inner.estimator().snapshot();
        let n = w.states.len() + w.poses.len();
        let mut s = Snapshot {
            t_ns: w.t_ns,
            window_t_ns: Vec::with_capacity(n),
            window_poses: Vec::with_capacity(n),
            window_keyframe: Vec::with_capacity(n),
            kf_ids: stats.kf_ids.clone(),
            marginalized: w.marginalized.clone(),
            landmark_ids: Vec::with_capacity(w.landmarks.len()),
            landmark_hosts: Vec::with_capacity(w.landmarks.len()),
            landmark_positions: Vec::with_capacity(w.landmarks.len()),
            num_observations: stats.num_observations,
            est_ms: stats.timings.measure_ns as f64 / 1e6,
        };
        for st in w.states.iter().chain(w.poses.iter()) {
            let q = st.t_w_i.rotation.quaternion_xyzw();
            let t = st.t_w_i.translation;
            s.window_t_ns.push(st.t_ns);
            s.window_poses.push([
                f64::from(t.x),
                f64::from(t.y),
                f64::from(t.z),
                f64::from(q[0]),
                f64::from(q[1]),
                f64::from(q[2]),
                f64::from(q[3]),
            ]);
            s.window_keyframe.push(st.keyframe);
        }
        for lm in &w.landmarks {
            s.landmark_ids.push(lm.id.0 as i64);
            s.landmark_hosts.push(lm.host.frame_id);
            s.landmark_positions.push([
                f64::from(lm.position_w.x),
                f64::from(lm.position_w.y),
                f64::from(lm.position_w.z),
            ]);
        }
        Some(s)
    }

    pub fn flow_frame(&self) -> Option<FlowObs> {
        let t_ns = self.inner.frontend().t_ns()?;
        let frame = self.inner.frontend().frame();
        let cams = frame
            .cameras
            .iter()
            .map(|kps| {
                let ids: Vec<i64> = kps.ids.iter().map(|id| id.0 as i64).collect();
                let pos: Vec<[f64; 2]> = (0..kps.len())
                    .map(|slot| {
                        let w = kps.transforms.coefficients(slot); // [m00, m01, m10, m11, tx, ty]
                        [f64::from(w[4]), f64::from(w[5])]
                    })
                    .collect();
                (ids, pos)
            })
            .collect();
        Some(FlowObs { t_ns, cams })
    }
}

/// The image size the calibration is for, per camera: `[width, height]`.
pub fn resolutions(calib_json: &str) -> Result<Vec<[usize; 2]>, String> {
    let calibration: Calibration<f64> =
        Calibration::from_json_str(calib_json).map_err(|e| e.to_string())?;
    Ok(calibration
        .resolution
        .iter()
        .map(|r| [r[0] as usize, r[1] as usize])
        .collect())
}

/// What the first frameset pays and no later one does - on the GPU lane about a second, in
/// which the kernels are compiled - paid here, on a VIO of its own and on synthetic framesets,
/// before a real one arrives. The compiled kernels belong to the process, so the VIO made
/// after this one finds them. Returns the milliseconds each synthetic set took.
pub fn warm_up(
    calib_json: &str,
    config_json: &str,
    threads: usize,
    gpu: bool,
) -> Result<Vec<f64>, String> {
    const BLOCK: usize = 16;
    const STEP_NS: i64 = 5_000_000;
    let res = resolutions(calib_json)?;
    let [w, h] = *res.first().ok_or("the calibration has no camera")?;
    let mut vio = Vio::new(calib_json, config_json, threads, gpu)?;
    // blocks of random grey: corners for the detector, a different image for every camera,
    // the same in every set for the tracker
    let mut seed = 0x9E37_79B9_7F4A_7C15_u64;
    let mut grey = || {
        seed ^= seed << 13;
        seed ^= seed >> 7;
        seed ^= seed << 17;
        (seed >> 32) as u8
    };
    let across = w / BLOCK + 1;
    let frames: Vec<Vec<u8>> = (0..vio.camera_count())
        .map(|_| {
            let cells: Vec<u8> = (0..across * (h / BLOCK + 1)).map(|_| grey()).collect();
            let mut image = vec![0u8; w * h];
            for (i, px) in image.iter_mut().enumerate() {
                *px = cells[(i / w / BLOCK) * across + (i % w) / BLOCK];
            }
            image
        })
        .collect();
    let mut took = Vec::new();
    let mut t_imu = 1_000_000_000_i64;
    for k in 1..=3_i64 {
        let t = 1_000_000_000 + k * 10 * STEP_NS;
        while t_imu <= t + STEP_NS {
            vio.push_imu(t_imu, [0.0; 3], [0.0, 0.0, 9.80665])
                .map_err(|e| e.to_string())?;
            t_imu += STEP_NS;
        }
        let started = std::time::Instant::now();
        vio.track(t, &frames, w, h).map_err(|e| e.to_string())?;
        took.push(started.elapsed().as_secs_f64() * 1e3);
    }
    Ok(took)
}

/// `int(r.status)` of the Python boundary.
pub fn status_int(s: VioStatus) -> i64 {
    match s {
        VioStatus::NeedMoreImu => 0,
        VioStatus::Tracking => 1,
    }
}

/// The columns of slamrs_vio.csv, as scripts/slamrs/run_slamrs.py writes them.
pub const CSV_HEADER: &str = "t_ns,status,tx,ty,tz,qx,qy,qz,qw,vx,vy,vz,bax,bay,baz,bgx,bgy,bgz,num_obs,num_landmarks,track_ms,fe_ms,est_ms";

/// One row of slamrs_vio.csv: the replay and the live run write the same bytes for the same pose.
pub fn csv_row(
    t_ns: i64,
    r: &VioResult,
    num_obs: usize,
    num_landmarks: usize,
    track_ms: f64,
    fe_ms: f64,
    est_ms: f64,
) -> String {
    use crate::fmtg::g9;
    let mut row = format!("{},{}", t_ns, status_int(r.status));
    for v in r
        .world_from_rig
        .iter()
        .chain(r.velocity.iter())
        .chain(r.accel_bias.iter())
        .chain(r.gyro_bias.iter())
    {
        row.push(',');
        row.push_str(&g9(*v));
    }
    for v in [
        num_obs as f64,
        num_landmarks as f64,
        track_ms,
        fe_ms,
        est_ms,
    ] {
        row.push(',');
        row.push_str(&g9(v));
    }
    row
}
