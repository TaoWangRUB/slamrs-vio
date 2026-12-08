// link_tool - slamrs_link.hpp checked and exercised without a rig.
//
//   link_tool selftest
//       the header's bytes, the halving (NEON against scalar where there is NEON), and a
//       Sender talking to a socket this process listens on: order, sequence numbers, drops
//   link_tool halve WIDTH HEIGHT IN.raw OFFSET OUT
//       one frame of a raw log halved, to compare with what `slamrs-lc halve` writes
//   link_tool send LOGDIR [--to ENDPOINT] [--max-frames N]
//       a full-size raw log through a Sender that drops nothing. Into
//       `slamrs-lc live --once --policy all` it must give the replay's poses to the byte:
//       that is the proof that this header and link.rs speak the same format
//   link_tool watch [--from ENDPOINT] [--max N]
//       the poses of a running `live`, printed as `slamrs-lc watch` prints them
#include <sys/mman.h>
#include <sys/stat.h>

#include <algorithm>
#include <cinttypes>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <random>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "slamrs_link.hpp"

using namespace slamrs_link;

namespace {

int failures = 0;

void check(bool ok, const std::string& what) {
  if (!ok) {
    ++failures;
    std::printf("FAIL  %s\n", what.c_str());
  } else {
    std::printf("ok    %s\n", what.c_str());
  }
}

std::string arg_after(int argc, char** argv, const char* flag, const char* fallback) {
  for (int i = 2; i + 1 < argc; ++i)
    if (std::strcmp(argv[i], flag) == 0) return argv[i + 1];
  return fallback;
}

// ---- selftest -----------------------------------------------------------------------------

struct Received {
  uint16_t kind;
  uint32_t aux;
  int64_t t_ns;
  uint64_t seq;
  std::vector<uint8_t> payload;
};

bool read_message(int fd, Received* m, int timeout_ms) {
  uint8_t h[kHeaderLen];
  if (!detail::read_all(fd, h, kHeaderLen, timeout_ms)) return false;
  if (std::memcmp(h, "SRLK", 4) != 0 || detail::get16(h + 4) != kVersion) return false;
  m->kind = detail::get16(h + 6);
  m->aux = detail::get32(h + 12);
  m->t_ns = static_cast<int64_t>(detail::get64(h + 16));
  m->seq = detail::get64(h + 24);
  m->payload.resize(detail::get32(h + 8));
  return m->payload.empty() ||
         detail::read_all(fd, m->payload.data(), m->payload.size(), timeout_ms);
}

int listen_abstract(const std::string& name) {
  sockaddr_un sa{};
  sa.sun_family = AF_UNIX;
  std::memcpy(sa.sun_path + 1, name.data(), name.size());
  const socklen_t len = static_cast<socklen_t>(offsetof(sockaddr_un, sun_path) + 1 + name.size());
  const int fd = ::socket(AF_UNIX, SOCK_STREAM, 0);
  if (fd < 0 || ::bind(fd, reinterpret_cast<sockaddr*>(&sa), len) != 0 || ::listen(fd, 4) != 0) {
    std::perror("listen");
    std::exit(2);
  }
  return fd;
}

int accept_within(int lfd, int timeout_ms) {
  pollfd p{lfd, POLLIN, 0};
  if (::poll(&p, 1, timeout_ms) != 1) return -1;
  return ::accept(lfd, nullptr, nullptr);
}

int selftest() {
  // the header, byte for byte
  {
    uint8_t h[kHeaderLen];
    detail::put_header(h, kFrame, 0x01020304u, 2u | (2u << 16), 0x1122334455667788LL,
                       0x0102030405060708ULL);
    const uint8_t want[kHeaderLen] = {'S',  'R',  'L',  'K',  1,    0,    3,    0,
                                      0x04, 0x03, 0x02, 0x01, 0x02, 0x00, 0x02, 0x00,
                                      0x88, 0x77, 0x66, 0x55, 0x44, 0x33, 0x22, 0x11,
                                      0x08, 0x07, 0x06, 0x05, 0x04, 0x03, 0x02, 0x01};
    check(std::memcmp(h, want, kHeaderLen) == 0, "header layout");
  }

  // the halving: known values, then NEON against scalar on noise at awkward widths
  {
    const uint8_t r0[8] = {255, 255, 0, 0, 0, 0, 1, 2};
    const uint8_t r1[8] = {255, 255, 0, 1, 1, 1, 3, 4};
    uint8_t out[4];
    halve_row_scalar(r0, r1, out, 4);
    check(out[0] == 255 && out[1] == 0 && out[2] == 1 && out[3] == 3,
          "halving rounds to nearest: (a+b+c+d+2)>>2");
    std::mt19937 rng(7);
    bool same = true;
    for (size_t ow : {1u, 7u, 8u, 9u, 23u, 728u}) {
      std::vector<uint8_t> a(2 * ow + 16), b(2 * ow + 16), x(ow), y(ow);
      for (int rep = 0; rep < 50; ++rep) {
        for (auto& v : a) v = static_cast<uint8_t>(rng());
        for (auto& v : b) v = static_cast<uint8_t>(rng());
        if (rep == 0) std::fill(a.begin(), a.end(), 255), std::fill(b.begin(), b.end(), 255);
        halve_row(a.data(), b.data(), x.data(), ow);
        halve_row_scalar(a.data(), b.data(), y.data(), ow);
        same = same && x == y;
      }
    }
#ifdef SLAMRS_LINK_NEON
    check(same, "halving: NEON equals scalar");
#else
    check(same, "halving: scalar only on this machine (no NEON to compare)");
#endif
  }

  // a Sender against a socket of our own
  const std::string name = "slamrs-link-selftest-" + std::to_string(::getpid());
  const int lfd = listen_abstract(name);
  {
    Options o;
    o.endpoint = "unix:@" + name;
    o.name = "selftest";
    o.max_queue = 4;
    o.reconnect_ms = 50;
    Sender s(o);
    check(s.valid(), "endpoint unix:@NAME understood");
    const int fd = accept_within(lfd, 3000);
    check(fd >= 0, "sender connects");
    Received m;
    check(read_message(fd, &m, 2000) && m.kind == kHello &&
              std::string(m.payload.begin(), m.payload.end()) ==
                  "role=source name=selftest clock=monotonic",
          "HELLO first");

    const double acc[3] = {0.5, -9.81, 1e-3}, gyr[3] = {-0.25, 0.125, 3.0};
    s.imu(1234567890123LL, acc, gyr);
    bool ok = read_message(fd, &m, 2000) && m.kind == kImu && m.seq == 1 &&
              m.t_ns == 1234567890123LL && m.payload.size() == kImuPayload;
    for (int k = 0; ok && k < 3; ++k)
      ok = detail::getf64(m.payload.data() + 8 * k) == acc[k] &&
           detail::getf64(m.payload.data() + 24 + 8 * k) == gyr[k];
    check(ok, "IMU sample round trip");

    // a 6x4 image with a pitch of 8: the padding must not reach the pixels
    uint8_t img[4 * 8];
    for (int y = 0; y < 4; ++y)
      for (int x = 0; x < 8; ++x) img[y * 8 + x] = static_cast<uint8_t>(x < 6 ? 10 * y + x : 200);
    s.frame_halved(3, 42, img, 8, 6, 4);
    ok = read_message(fd, &m, 2000) && m.kind == kFrame && m.seq == 2 && m.t_ns == 42 &&
         m.aux == (3u | (2u << 16)) && m.payload.size() == 8 + 3 * 2 &&
         detail::get32(m.payload.data()) == 3 && detail::get32(m.payload.data() + 4) == 2;
    // block (0,0): 0 1 / 10 11 -> (22+2)>>2 = 6; block (2,1): 24 25 / 34 35 -> (118+2)>>2 = 30
    ok = ok && m.payload[8] == 6 && m.payload[8 + 5] == 30;
    check(ok, "frame halved from a pitched buffer");

    s.frame(1, 1, 43, img, 8, 6, 4);
    ok = read_message(fd, &m, 2000) && m.kind == kFrame && m.seq == 3 &&
         m.aux == (1u | (1u << 16)) && m.payload.size() == 8 + 24 && m.payload[8 + 6] == 10 &&
         m.payload[8 + 23] == 35;
    check(ok, "frame as it is");

    // the peer stops reading: the queue keeps the newest and counts the rest
    const std::vector<uint8_t> big(1 << 20, 7);
    for (int i = 0; i < 40; ++i) s.frame(0, 1, 100 + i, big.data(), 1024, 1024, 1024);
    Stats st = s.stats();
    check(st.dropped > 0 && st.queued <= 4, "a full queue drops the oldest and never grows");
    uint64_t last_seq = 3, gaps = 0, got = 0;
    int64_t last_t = 0;
    for (;;) {
      if (!read_message(fd, &m, 500)) break;
      gaps += m.seq - last_seq - 1;
      last_seq = m.seq;
      last_t = m.t_ns;
      ++got;
    }
    st = s.stats();
    check(got > 0 && last_t == 139 && gaps == st.dropped && last_seq == st.produced,
          "sequence gaps equal the sender's drop count, and the newest frame arrives");

    // the peer goes away and comes back
    ::close(fd);
    for (int i = 0; i < 20 && s.stats().connected; ++i) {
      s.imu(1, acc, gyr);
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    const int fd2 = accept_within(lfd, 3000);
    check(fd2 >= 0 && read_message(fd2, &m, 2000) && m.kind == kHello, "reconnects with a HELLO");
    s.end();
    bool saw_end = false;
    while (read_message(fd2, &m, 500)) saw_end = m.kind == kEnd;
    check(saw_end && s.stats().connects == 2, "END arrives on the new connection");
    ::close(fd2);
  }

  // a Subscriber against the same socket
  {
    Subscriber sub("unix:@" + name, "selftest");
    Pose p;
    std::thread peer([&] {
      const int fd = accept_within(lfd, 3000);
      Received m;
      if (fd < 0 || !read_message(fd, &m, 2000)) return;
      uint8_t msg[kHeaderLen + kPosePayload] = {};
      detail::put_header(msg, kPose, kPosePayload, 0, 987654321LL, 5);
      uint8_t* q = msg + kHeaderLen;
      detail::put32(q, 1);
      detail::put32(q + 4, 2);
      for (int k = 0; k < 16; ++k) detail::putf64(q + 8 + 8 * k, 0.5 * (k + 1));
      detail::put32(q + 136, 111);
      detail::put32(q + 140, 22);
      const float tr = 48.5f, age = 61.25f;
      std::memcpy(q + 144, &tr, 4);
      std::memcpy(q + 148, &age, 4);
      std::this_thread::sleep_for(std::chrono::milliseconds(300));
      detail::write_all(fd, msg, sizeof msg);
      std::this_thread::sleep_for(std::chrono::milliseconds(200));
      ::close(fd);
    });
    const bool early = sub.next(&p, 100);  // nothing yet: not a failure, the connection stays
    const bool ok = !early && sub.connected() && sub.next(&p, 3000) && p.t_ns == 987654321LL &&
                    p.seq == 5 && p.status == 1 && p.skipped == 2 && p.world_from_rig[0] == 0.5 &&
                    p.world_from_rig[6] == 3.5 && p.velocity[0] == 4.0 && p.accel_bias[2] == 6.5 &&
                    p.gyro_bias[2] == 8.0 && p.num_obs == 111 && p.num_landmarks == 22 &&
                    p.track_ms == 48.5f && p.age_ms == 61.25f;
    check(ok, "pose round trip through a Subscriber that waited");
    peer.join();
    check(!sub.next(&p, 500) && !sub.connected(), "a closed stream is noticed");
  }
  ::close(lfd);

  Options bad;
  bad.endpoint = "udp:nowhere";
  Sender nope(bad);
  check(!nope.valid(), "an endpoint that is not understood is refused");

  std::printf("%s\n", failures == 0 ? "selftest passed" : "SELFTEST FAILED");
  return failures == 0 ? 0 : 1;
}

// ---- raw logs -----------------------------------------------------------------------------

struct Mapped {
  const uint8_t* data = nullptr;
  size_t size = 0;
};

Mapped map_file(const std::string& path) {
  Mapped m;
  const int fd = ::open(path.c_str(), O_RDONLY);
  struct stat st {};
  if (fd < 0 || fstat(fd, &st) != 0) {
    std::perror(path.c_str());
    std::exit(2);
  }
  m.size = static_cast<size_t>(st.st_size);
  void* p = mmap(nullptr, m.size, PROT_READ, MAP_PRIVATE, fd, 0);
  ::close(fd);
  if (p == MAP_FAILED) {
    std::perror(path.c_str());
    std::exit(2);
  }
  m.data = static_cast<const uint8_t*>(p);
  return m;
}

int halve_one(int argc, char** argv) {
  if (argc != 7) {
    std::fprintf(stderr, "usage: link_tool halve WIDTH HEIGHT IN.raw OFFSET OUT\n");
    return 2;
  }
  const size_t w = std::strtoul(argv[2], nullptr, 10), h = std::strtoul(argv[3], nullptr, 10);
  const Mapped in = map_file(argv[4]);
  const size_t off = std::strtoull(argv[5], nullptr, 10);
  if (off + w * h > in.size) {
    std::fprintf(stderr, "offset %zu + %zux%zu is past the end of %s\n", off, w, h, argv[4]);
    return 2;
  }
  std::vector<uint8_t> out((w / 2) * (h / 2));
  for (size_t y = 0; y < h / 2; ++y)
    halve_row(in.data + off + 2 * y * w, in.data + off + (2 * y + 1) * w,
              out.data() + y * (w / 2), w / 2);
  std::ofstream(argv[6], std::ios::binary)
      .write(reinterpret_cast<const char*>(out.data()), static_cast<std::streamsize>(out.size()));
  return 0;
}

struct LogFrame {
  int64_t t_ns;
  unsigned cam;
  size_t offset;
};

struct LogImu {
  int64_t t_ns;
  double acc[3], gyr[3];
};

int send_log(int argc, char** argv) {
  if (argc < 3) {
    std::fprintf(stderr, "usage: link_tool send LOGDIR [--to ENDPOINT] [--max-frames N]\n");
    return 2;
  }
  const std::string dir = argv[2];
  const size_t max_frames = std::strtoul(arg_after(argc, argv, "--max-frames", "0").c_str(), nullptr, 10);

  size_t width = 0, height = 0, cameras = 4;
  {
    std::ifstream g(dir + "/geometry.txt");
    std::string key;
    size_t value;
    while (g >> key) {
      if (key == "encoding") {
        g >> key;
        continue;
      }
      if (!(g >> value)) break;
      if (key == "width") width = value;
      if (key == "height") height = value;
      if (key == "cameras") cameras = value;
    }
  }
  if (width == 0 || height == 0) {
    std::fprintf(stderr, "%s/geometry.txt: no width and height\n", dir.c_str());
    return 2;
  }

  std::vector<Mapped> raws;
  std::vector<LogFrame> frames;
  for (unsigned c = 0; c < cameras; ++c) {
    const std::string n = std::to_string(c + 1);
    raws.push_back(map_file(dir + "/cam" + n + ".raw"));
    std::ifstream idx(dir + "/cam" + n + "_index.csv");
    std::string line;
    while (std::getline(idx, line)) {
      long long t;
      unsigned long long off;
      if (std::sscanf(line.c_str(), "%lld,%llu", &t, &off) != 2) continue;  // comments, header
      if (off + width * height > raws[c].size) continue;                     // a frame cut short
      frames.push_back({t, c, static_cast<size_t>(off)});
    }
  }
  std::stable_sort(frames.begin(), frames.end(), [](const LogFrame& a, const LogFrame& b) {
    return a.t_ns != b.t_ns ? a.t_ns < b.t_ns : a.cam < b.cam;
  });
  if (max_frames > 0 && frames.size() > max_frames) frames.resize(max_frames);

  std::vector<LogImu> imu;
  {
    std::ifstream f(dir + "/imu0.csv");
    std::string line;
    while (std::getline(f, line)) {
      LogImu s{};
      double temp;
      long long t, seq;
      // a row cut short by the end of the recording has fewer fields and is left out
      if (std::sscanf(line.c_str(), "%lld,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lld", &t, &s.acc[0],
                      &s.acc[1], &s.acc[2], &s.gyr[0], &s.gyr[1], &s.gyr[2], &temp, &seq) != 9)
        continue;
      s.t_ns = t;
      imu.push_back(s);
    }
  }
  if (frames.empty() || imu.empty()) {
    std::fprintf(stderr, "%s: %zu frames, %zu IMU samples\n", dir.c_str(), frames.size(), imu.size());
    return 2;
  }

  Options o;
  o.endpoint = arg_after(argc, argv, "--to", kDefaultEndpoint);
  o.name = "link_tool";
  o.clock = "log";
  o.max_queue = 8;
  o.block_when_full = true;  // a log has no clock to keep up with: nothing is dropped
  Sender s(o);
  if (!s.valid()) {
    std::fprintf(stderr, "endpoint %s: expected tcp:HOST:PORT, unix:/PATH or unix:@NAME\n",
                 o.endpoint.c_str());
    return 2;
  }
  std::printf("send: %zu frames of %zux%zu from %zu cameras, %zu IMU samples -> %s\n",
              frames.size(), width, height, cameras, imu.size(), o.endpoint.c_str());

  // every IMU sample up to 100 ms past a frame goes before it, as a rig's would have arrived
  const int64_t ahead = 100000000;
  size_t ii = 0;
  for (const LogFrame& f : frames) {
    for (; ii < imu.size() && imu[ii].t_ns <= f.t_ns + ahead; ++ii)
      s.imu(imu[ii].t_ns, imu[ii].acc, imu[ii].gyr);
    s.frame_halved(f.cam, f.t_ns, raws[f.cam].data + f.offset, width,
                   static_cast<uint32_t>(width), static_cast<uint32_t>(height));
  }
  for (; ii < imu.size() && imu[ii].t_ns <= frames.back().t_ns + ahead; ++ii)
    s.imu(imu[ii].t_ns, imu[ii].acc, imu[ii].gyr);
  s.end();
  const bool drained = s.drain(600000);
  const Stats st = s.stats();
  std::printf("send: %" PRIu64 " messages produced, %" PRIu64 " sent, %" PRIu64
              " dropped, %" PRIu64 " connection(s)%s\n",
              st.produced, st.sent, st.dropped, st.connects, drained ? "" : "; NOT DRAINED");
  return drained && st.dropped == 0 && st.connects == 1 ? 0 : 1;
}

int watch(int argc, char** argv) {
  const std::string from = arg_after(argc, argv, "--from", kDefaultEndpoint);
  const size_t max = std::strtoul(arg_after(argc, argv, "--max", "0").c_str(), nullptr, 10);
  Subscriber sub(from, "link_tool");
  if (!sub.valid()) {
    std::fprintf(stderr, "endpoint %s: expected tcp:HOST:PORT, unix:/PATH or unix:@NAME\n",
                 from.c_str());
    return 2;
  }
  std::printf("t_ns,status,tx,ty,tz,qx,qy,qz,qw,track_ms,age_ms,skipped,num_landmarks\n");
  Pose p;
  bool was_connected = false;
  for (size_t n = 0; max == 0 || n < max;) {
    if (!sub.next(&p, 1000)) {
      if (was_connected && !sub.connected()) return 0;  // live stopped
      if (!sub.connected()) std::this_thread::sleep_for(std::chrono::milliseconds(200));
      continue;
    }
    was_connected = true;
    const double* w = p.world_from_rig;
    std::printf("%" PRId64 ",%u,%.4f,%.4f,%.4f,%.5f,%.5f,%.5f,%.5f,%.1f,%.1f,%u,%u\n", p.t_ns,
                p.status, w[0], w[1], w[2], w[3], w[4], w[5], w[6], p.track_ms, p.age_ms,
                p.skipped, p.num_landmarks);
    std::fflush(stdout);
    ++n;
  }
  return 0;
}

}  // namespace

int main(int argc, char** argv) {
  const std::string cmd = argc > 1 ? argv[1] : "";
  if (cmd == "selftest") return selftest();
  if (cmd == "halve") return halve_one(argc, argv);
  if (cmd == "send") return send_log(argc, argv);
  if (cmd == "watch") return watch(argc, argv);
  std::fprintf(stderr, "usage: link_tool selftest | halve ... | send LOGDIR ... | watch ...\n");
  return 2;
}
