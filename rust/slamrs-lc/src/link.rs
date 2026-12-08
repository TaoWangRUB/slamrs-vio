//! The live link: how camera frames and IMU samples reach `slamrs-lc live`, and how its poses
//! leave it. One stream socket per peer, messages of a fixed 32-byte header and a payload, all
//! little-endian. docs/live-link.md is the reference; link/cpp/slamrs_link.hpp is the sender the
//! rig's capture and IMU nodes use.
//!
//! ```text
//!  0  u32  magic    "SRLK"
//!  4  u16  version  1
//!  6  u16  kind     1 HELLO  2 IMU  3 FRAME  4 POSE  5 END
//!  8  u32  len      payload bytes
//! 12  u32  aux      FRAME: camera index | scale << 16; otherwise 0
//! 16  i64  t_ns     the sample's or frame's own stamp
//! 24  u64  seq      counts every message the sender produced on this connection, sent or
//!                   dropped, so a gap tells the receiver what the sender could not deliver
//! ```
use std::io::{self, Read, Write};
use std::net::{TcpListener, TcpStream};
use std::os::unix::net::{UnixListener, UnixStream};
use std::path::PathBuf;
use std::time::Duration;

pub const MAGIC: u32 = u32::from_le_bytes(*b"SRLK");
pub const VERSION: u16 = 1;
pub const HEADER_LEN: usize = 32;
/// No message is larger than this; a header that says otherwise is not ours.
pub const MAX_PAYLOAD: u32 = 64 << 20;
pub const DEFAULT_ENDPOINT: &str = "tcp:127.0.0.1:47800";

pub const KIND_HELLO: u16 = 1;
pub const KIND_IMU: u16 = 2;
pub const KIND_FRAME: u16 = 3;
pub const KIND_POSE: u16 = 4;
pub const KIND_END: u16 = 5;

pub const IMU_PAYLOAD: usize = 48;
pub const POSE_PAYLOAD: usize = 152;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Header {
    pub kind: u16,
    pub len: u32,
    pub aux: u32,
    pub t_ns: i64,
    pub seq: u64,
}

impl Header {
    pub fn encode(&self) -> [u8; HEADER_LEN] {
        let mut b = [0u8; HEADER_LEN];
        b[0..4].copy_from_slice(&MAGIC.to_le_bytes());
        b[4..6].copy_from_slice(&VERSION.to_le_bytes());
        b[6..8].copy_from_slice(&self.kind.to_le_bytes());
        b[8..12].copy_from_slice(&self.len.to_le_bytes());
        b[12..16].copy_from_slice(&self.aux.to_le_bytes());
        b[16..24].copy_from_slice(&self.t_ns.to_le_bytes());
        b[24..32].copy_from_slice(&self.seq.to_le_bytes());
        b
    }

    pub fn decode(b: &[u8; HEADER_LEN]) -> io::Result<Self> {
        let u32_at = |i: usize| u32::from_le_bytes([b[i], b[i + 1], b[i + 2], b[i + 3]]);
        let u16_at = |i: usize| u16::from_le_bytes([b[i], b[i + 1]]);
        let mut eight = [0u8; 8];
        if u32_at(0) != MAGIC {
            return Err(bad("not a slamrs link message (magic)"));
        }
        let version = u16_at(4);
        if version != VERSION {
            return Err(bad(&format!(
                "link version {version}, this binary speaks {VERSION}"
            )));
        }
        let len = u32_at(8);
        if len > MAX_PAYLOAD {
            return Err(bad(&format!("payload of {len} bytes")));
        }
        eight.copy_from_slice(&b[16..24]);
        let t_ns = i64::from_le_bytes(eight);
        eight.copy_from_slice(&b[24..32]);
        Ok(Self {
            kind: u16_at(6),
            len,
            aux: u32_at(12),
            t_ns,
            seq: u64::from_le_bytes(eight),
        })
    }
}

fn bad(msg: &str) -> io::Error {
    io::Error::new(io::ErrorKind::InvalidData, msg.to_string())
}

pub fn read_header(r: &mut impl Read) -> io::Result<Header> {
    let mut b = [0u8; HEADER_LEN];
    r.read_exact(&mut b)?;
    Header::decode(&b)
}

/// A header and its payload in one write.
pub fn write_small(w: &mut impl Write, h: Header, payload: &[u8]) -> io::Result<()> {
    debug_assert_eq!(h.len as usize, payload.len());
    let mut buf = Vec::with_capacity(HEADER_LEN + payload.len());
    buf.extend_from_slice(&h.encode());
    buf.extend_from_slice(payload);
    w.write_all(&buf)
}

pub fn hello(role: &str, name: &str, clock: &str) -> Vec<u8> {
    format!("role={role} name={name} clock={clock}").into_bytes()
}

/// `key=value` words of a HELLO payload.
pub fn hello_field<'a>(text: &'a str, key: &str) -> Option<&'a str> {
    text.split_whitespace()
        .find_map(|w| w.strip_prefix(key).and_then(|r| r.strip_prefix('=')))
}

pub fn write_hello(w: &mut impl Write, role: &str, name: &str, clock: &str) -> io::Result<()> {
    let p = hello(role, name, clock);
    let h = Header {
        kind: KIND_HELLO,
        len: p.len() as u32,
        aux: 0,
        t_ns: 0,
        seq: 0,
    };
    write_small(w, h, &p)
}

pub fn write_imu(
    w: &mut impl Write,
    seq: u64,
    t_ns: i64,
    acc: &[f64; 3],
    gyr: &[f64; 3],
) -> io::Result<()> {
    let mut p = [0u8; IMU_PAYLOAD];
    for (k, v) in acc.iter().chain(gyr.iter()).enumerate() {
        p[8 * k..8 * k + 8].copy_from_slice(&v.to_le_bytes());
    }
    let h = Header {
        kind: KIND_IMU,
        len: IMU_PAYLOAD as u32,
        aux: 0,
        t_ns,
        seq,
    };
    write_small(w, h, &p)
}

/// (accelerometer, gyro) of an IMU payload.
pub fn parse_imu(p: &[u8; IMU_PAYLOAD]) -> ([f64; 3], [f64; 3]) {
    let f = |k: usize| {
        let mut b = [0u8; 8];
        b.copy_from_slice(&p[8 * k..8 * k + 8]);
        f64::from_le_bytes(b)
    };
    ([f(0), f(1), f(2)], [f(3), f(4), f(5)])
}

/// One camera's frame: `scale` is the downscale already applied (2 = halved), pixels are mono8
/// rows of `width` bytes.
#[allow(clippy::too_many_arguments)]
pub fn write_frame(
    w: &mut impl Write,
    seq: u64,
    t_ns: i64,
    cam: u16,
    scale: u16,
    width: u32,
    height: u32,
    pixels: &[u8],
) -> io::Result<()> {
    debug_assert_eq!(pixels.len(), width as usize * height as usize);
    let h = Header {
        kind: KIND_FRAME,
        len: 8 + pixels.len() as u32,
        aux: u32::from(cam) | (u32::from(scale) << 16),
        t_ns,
        seq,
    };
    let mut head = [0u8; HEADER_LEN + 8];
    head[..HEADER_LEN].copy_from_slice(&h.encode());
    head[HEADER_LEN..HEADER_LEN + 4].copy_from_slice(&width.to_le_bytes());
    head[HEADER_LEN + 4..].copy_from_slice(&height.to_le_bytes());
    w.write_all(&head)?;
    w.write_all(pixels)
}

pub fn write_end(w: &mut impl Write, seq: u64) -> io::Result<()> {
    let h = Header {
        kind: KIND_END,
        len: 0,
        aux: 0,
        t_ns: 0,
        seq,
    };
    write_small(w, h, &[])
}

/// What `live` sends its subscribers for every tracked set.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Pose {
    pub t_ns: i64,
    /// 1 = tracking.
    pub status: u32,
    /// Sets that arrived and were not tracked since the previous pose.
    pub skipped: u32,
    /// `[tx, ty, tz, qx, qy, qz, qw]`, world from rig (the IMU frame).
    pub world_from_rig: [f64; 7],
    pub velocity: [f64; 3],
    pub accel_bias: [f64; 3],
    pub gyro_bias: [f64; 3],
    pub num_obs: u32,
    pub num_landmarks: u32,
    pub track_ms: f32,
    /// From the arrival of the set's last frame to this pose.
    pub age_ms: f32,
}

impl Pose {
    pub fn encode(&self, seq: u64) -> Vec<u8> {
        let mut p = Vec::with_capacity(HEADER_LEN + POSE_PAYLOAD);
        let h = Header {
            kind: KIND_POSE,
            len: POSE_PAYLOAD as u32,
            aux: 0,
            t_ns: self.t_ns,
            seq,
        };
        p.extend_from_slice(&h.encode());
        p.extend_from_slice(&self.status.to_le_bytes());
        p.extend_from_slice(&self.skipped.to_le_bytes());
        for v in self
            .world_from_rig
            .iter()
            .chain(self.velocity.iter())
            .chain(self.accel_bias.iter())
            .chain(self.gyro_bias.iter())
        {
            p.extend_from_slice(&v.to_le_bytes());
        }
        p.extend_from_slice(&self.num_obs.to_le_bytes());
        p.extend_from_slice(&self.num_landmarks.to_le_bytes());
        p.extend_from_slice(&self.track_ms.to_le_bytes());
        p.extend_from_slice(&self.age_ms.to_le_bytes());
        debug_assert_eq!(p.len(), HEADER_LEN + POSE_PAYLOAD);
        p
    }

    pub fn decode(t_ns: i64, p: &[u8; POSE_PAYLOAD]) -> Self {
        let u = |i: usize| u32::from_le_bytes([p[i], p[i + 1], p[i + 2], p[i + 3]]);
        let f = |i: usize| {
            let mut b = [0u8; 8];
            b.copy_from_slice(&p[i..i + 8]);
            f64::from_le_bytes(b)
        };
        let mut v = [0.0f64; 16];
        for (k, x) in v.iter_mut().enumerate() {
            *x = f(8 + 8 * k);
        }
        let mut world_from_rig = [0.0; 7];
        world_from_rig.copy_from_slice(&v[0..7]);
        Self {
            t_ns,
            status: u(0),
            skipped: u(4),
            world_from_rig,
            velocity: [v[7], v[8], v[9]],
            accel_bias: [v[10], v[11], v[12]],
            gyro_bias: [v[13], v[14], v[15]],
            num_obs: u(136),
            num_landmarks: u(140),
            track_ms: f32::from_le_bytes([p[144], p[145], p[146], p[147]]),
            age_ms: f32::from_le_bytes([p[148], p[149], p[150], p[151]]),
        }
    }
}

/// Where the link lives: `tcp:host:port`, `unix:/path/to.sock`, or on Linux `unix:@name` for
/// an abstract socket (shared by every container on the host's network, no file to clean up).
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Endpoint {
    Tcp(String),
    Unix(PathBuf),
    Abstract(String),
}

impl std::str::FromStr for Endpoint {
    type Err = String;
    fn from_str(s: &str) -> Result<Self, String> {
        if let Some(rest) = s.strip_prefix("tcp:") {
            if rest
                .rsplit_once(':')
                .is_some_and(|(h, p)| !h.is_empty() && p.parse::<u16>().is_ok())
            {
                return Ok(Self::Tcp(rest.to_string()));
            }
        } else if let Some(rest) = s.strip_prefix("unix:@") {
            if !rest.is_empty() {
                return Ok(Self::Abstract(rest.to_string()));
            }
        } else if let Some(rest) = s.strip_prefix("unix:") {
            if !rest.is_empty() {
                return Ok(Self::Unix(PathBuf::from(rest)));
            }
        }
        Err(format!(
            "endpoint {s:?}: expected tcp:HOST:PORT, unix:/PATH or unix:@NAME"
        ))
    }
}

impl std::fmt::Display for Endpoint {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Tcp(a) => write!(f, "tcp:{a}"),
            Self::Unix(p) => write!(f, "unix:{}", p.display()),
            Self::Abstract(n) => write!(f, "unix:@{n}"),
        }
    }
}

#[cfg(target_os = "linux")]
fn abstract_addr(name: &str) -> io::Result<std::os::unix::net::SocketAddr> {
    use std::os::linux::net::SocketAddrExt;
    std::os::unix::net::SocketAddr::from_abstract_name(name.as_bytes())
}

pub enum Stream {
    Tcp(TcpStream),
    Unix(UnixStream),
}

impl Stream {
    pub fn connect(e: &Endpoint) -> io::Result<Self> {
        match e {
            Endpoint::Tcp(a) => {
                let s = TcpStream::connect(a.as_str())?;
                s.set_nodelay(true)?;
                Ok(Self::Tcp(s))
            }
            Endpoint::Unix(p) => Ok(Self::Unix(UnixStream::connect(p)?)),
            #[cfg(target_os = "linux")]
            Endpoint::Abstract(n) => Ok(Self::Unix(UnixStream::connect_addr(&abstract_addr(n)?)?)),
            #[cfg(not(target_os = "linux"))]
            Endpoint::Abstract(_) => Err(bad("abstract unix sockets exist on Linux only")),
        }
    }

    /// Keep trying for `wait`: the peer may still be starting.
    pub fn connect_retry(e: &Endpoint, wait: Duration) -> io::Result<Self> {
        let t0 = std::time::Instant::now();
        loop {
            match Self::connect(e) {
                Ok(s) => return Ok(s),
                Err(err) if t0.elapsed() >= wait => return Err(err),
                Err(_) => std::thread::sleep(Duration::from_millis(100)),
            }
        }
    }
}

impl Read for Stream {
    fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        match self {
            Self::Tcp(s) => s.read(buf),
            Self::Unix(s) => s.read(buf),
        }
    }
}

impl Write for Stream {
    fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
        match self {
            Self::Tcp(s) => s.write(buf),
            Self::Unix(s) => s.write(buf),
        }
    }
    fn flush(&mut self) -> io::Result<()> {
        match self {
            Self::Tcp(s) => s.flush(),
            Self::Unix(s) => s.flush(),
        }
    }
}

pub enum Listener {
    Tcp(TcpListener),
    Unix(UnixListener),
}

impl Listener {
    pub fn bind(e: &Endpoint) -> io::Result<Self> {
        match e {
            Endpoint::Tcp(a) => Ok(Self::Tcp(TcpListener::bind(a.as_str())?)),
            Endpoint::Unix(p) => {
                // a socket file left by a run that was killed would refuse the bind
                if p.exists() && UnixStream::connect(p).is_err() {
                    let _ = std::fs::remove_file(p);
                }
                Ok(Self::Unix(UnixListener::bind(p)?))
            }
            #[cfg(target_os = "linux")]
            Endpoint::Abstract(n) => Ok(Self::Unix(UnixListener::bind_addr(&abstract_addr(n)?)?)),
            #[cfg(not(target_os = "linux"))]
            Endpoint::Abstract(_) => Err(bad("abstract unix sockets exist on Linux only")),
        }
    }

    pub fn accept(&self) -> io::Result<Stream> {
        match self {
            Self::Tcp(l) => {
                let (s, _) = l.accept()?;
                s.set_nodelay(true)?;
                Ok(Stream::Tcp(s))
            }
            Self::Unix(l) => Ok(Stream::Unix(l.accept()?.0)),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn header_round_trip_and_refusals() {
        let h = Header {
            kind: KIND_FRAME,
            len: 396_040,
            aux: 3 | (2 << 16),
            t_ns: 4_123_456_789_012,
            seq: 77,
        };
        let b = h.encode();
        assert_eq!(&b[0..4], b"SRLK");
        assert_eq!(Header::decode(&b).ok(), Some(h));
        let mut wrong = b;
        wrong[0] = b'X';
        assert!(Header::decode(&wrong).is_err());
        let mut newer = b;
        newer[4] = 2;
        assert!(Header::decode(&newer).is_err());
        let mut huge = b;
        huge[8..12].copy_from_slice(&(MAX_PAYLOAD + 1).to_le_bytes());
        assert!(Header::decode(&huge).is_err());
    }

    #[test]
    fn messages_round_trip_through_a_byte_stream() {
        let mut wire: Vec<u8> = Vec::new();
        write_hello(&mut wire, "source", "test", "local").unwrap();
        write_imu(&mut wire, 1, 1000, &[0.1, -9.8, 0.3], &[0.01, 0.02, -0.03]).unwrap();
        let px: Vec<u8> = (0..12u8).collect();
        write_frame(&mut wire, 2, 2000, 3, 2, 4, 3, &px).unwrap();
        let pose = Pose {
            t_ns: 2000,
            status: 1,
            skipped: 2,
            world_from_rig: [1.0, 2.0, 3.0, 0.0, 0.0, 0.0, 1.0],
            velocity: [0.1, 0.2, 0.3],
            accel_bias: [0.01, 0.02, 0.03],
            gyro_bias: [0.001, 0.002, 0.003],
            num_obs: 900,
            num_landmarks: 200,
            track_ms: 48.5,
            age_ms: 61.25,
        };
        wire.extend_from_slice(&pose.encode(3));
        write_end(&mut wire, 4).unwrap();

        let mut r = wire.as_slice();
        let h = read_header(&mut r).unwrap();
        assert_eq!(h.kind, KIND_HELLO);
        let mut text = vec![0u8; h.len as usize];
        r.read_exact(&mut text).unwrap();
        let text = String::from_utf8(text).unwrap();
        assert_eq!(hello_field(&text, "role"), Some("source"));
        assert_eq!(hello_field(&text, "clock"), Some("local"));
        assert_eq!(hello_field(&text, "nam"), None);

        let h = read_header(&mut r).unwrap();
        assert_eq!((h.kind, h.t_ns, h.seq), (KIND_IMU, 1000, 1));
        let mut p = [0u8; IMU_PAYLOAD];
        r.read_exact(&mut p).unwrap();
        assert_eq!(parse_imu(&p), ([0.1, -9.8, 0.3], [0.01, 0.02, -0.03]));

        let h = read_header(&mut r).unwrap();
        assert_eq!((h.kind, h.aux & 0xffff, h.aux >> 16), (KIND_FRAME, 3, 2));
        let mut wh = [0u8; 8];
        r.read_exact(&mut wh).unwrap();
        assert_eq!(u32::from_le_bytes([wh[0], wh[1], wh[2], wh[3]]), 4);
        let mut got = vec![0u8; h.len as usize - 8];
        r.read_exact(&mut got).unwrap();
        assert_eq!(got, px);

        let h = read_header(&mut r).unwrap();
        assert_eq!(h.kind, KIND_POSE);
        let mut p = [0u8; POSE_PAYLOAD];
        r.read_exact(&mut p).unwrap();
        assert_eq!(Pose::decode(h.t_ns, &p), pose);

        assert_eq!(read_header(&mut r).unwrap().kind, KIND_END);
        assert!(r.is_empty());
    }

    #[test]
    fn endpoints_parse() {
        assert_eq!(
            "tcp:127.0.0.1:47800".parse(),
            Ok(Endpoint::Tcp("127.0.0.1:47800".into()))
        );
        assert_eq!(
            "unix:/run/vio.sock".parse(),
            Ok(Endpoint::Unix("/run/vio.sock".into()))
        );
        assert_eq!("unix:@vio".parse(), Ok(Endpoint::Abstract("vio".into())));
        for bad in [
            "tcp:host",
            "tcp::1",
            "udp:1.2.3.4:5",
            "unix:",
            "unix:@",
            "47800",
        ] {
            assert!(bad.parse::<Endpoint>().is_err(), "{bad}");
        }
        assert_eq!(
            DEFAULT_ENDPOINT.parse::<Endpoint>().map(|e| e.to_string()),
            Ok(DEFAULT_ENDPOINT.to_string())
        );
    }
}
