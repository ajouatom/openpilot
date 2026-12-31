#pragma once

#include <sys/xattr.h>
#include <cstdint>
#include <string>
#include <vector>

// Only this logger instance's monotonic times are comparable. Never apply a
// correction to a previous boot, or rewrite video/log data or file mtimes.
class RouteClock {
public:
  void start(uint64_t mono, uint64_t wall) {
    start_ns = mono;
    initial_offset = wall > mono ? wall - mono : 0;
  }

  void sample(uint64_t mono, uint64_t wall, bool valid) {
    if (mono < start_ns || mono <= last_sample_ns) return;
    last_sample_ns = mono;
    if (!valid || wall <= mono || wall / billion < 1704067200 || wall / billion >= 2051222400) {
      offset_ns = 0;
      provisional = true;
      return;
    }
    // A later GPS or network fix can step the clock again mid-route.
    const auto reference = offset_ns ? offset_ns : initial_offset;
    offset_ns = wall - mono;
    const auto delta = offset_ns > reference ? offset_ns - reference : reference - offset_ns;
    provisional = provisional || !pending.empty() || delta >= 10 * billion;
    for (const auto &segment : pending) save(segment);
    pending.clear();
  }

  void close_segment(const std::string &path, uint64_t end) {
    if (end > start_ns) {
      if (!offset_ns) pending.push_back({path, start_ns, end});
      else if (provisional) save({path, start_ns, end});
    }
    provisional = false;
    start_ns = end;
  }

private:
  struct Segment {
    std::string path;
    uint64_t start, end;
  };
  static constexpr uint64_t billion = 1000000000ULL;
  uint64_t start_ns = 0, last_sample_ns = 0, initial_offset = 0, offset_ns = 0;
  bool provisional = false;
  std::vector<Segment> pending;

  void save(const Segment &s) const {
    const auto start = (s.start + offset_ns) / billion;
    const auto end = (s.end + offset_ns) / billion;
    const auto value = std::to_string(start) + " " + std::to_string(end > start ? end : start + 1);
    // Optional directory metadata. An unsupported filesystem, a deleted
    // segment or a missing attribute leaves the existing mtime fallback.
#ifdef __APPLE__
    setxattr(s.path.c_str(), "user.carrot.clock", value.data(), value.size(), 0, XATTR_NOFOLLOW);
#else
    lsetxattr(s.path.c_str(), "user.carrot.clock", value.data(), value.size(), 0);
#endif
  }
};
