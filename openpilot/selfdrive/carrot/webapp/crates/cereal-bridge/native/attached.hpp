#pragma once

#include "probe.hpp"
#include "msgq/msgq.h"

#include <csignal>
#include <fcntl.h>
#include <poll.h>
#include <sys/file.h>
#include <sys/mman.h>
#include <sys/random.h>
#include <sys/syscall.h>

namespace cw {
// For the collector process only. An isolated Linux PC publisher by default, the
// vehicle's own queues only after cw_select_device_queue.
// msgq_new_queue resizes the file and changes SIGUSR2. Its normal receive path
// also re-enrols an evicted reader, clearing every slot on a full queue.
class Attached {
  int fd = -1;
  msgq_header_t *header = nullptr;
  size_t size = 0;
  uint64_t writer = 0;
  uint64_t reader = 0;
  uint64_t slot = NUM_READERS;

  static uint64_t load(const uint64_t &word) {
    return __atomic_load_n(&word, __ATOMIC_SEQ_CST);
  }

  static void store(uint64_t &word, uint64_t value) {
    __atomic_store_n(&word, value, __ATOMIC_SEQ_CST);
  }

  static bool replace(uint64_t &word, uint64_t old, uint64_t value) {
    return __atomic_compare_exchange_n(&word, &old, value, false, __ATOMIC_SEQ_CST, __ATOMIC_SEQ_CST);
  }

  bool owns_slot() const {
    const auto count = load(header->num_readers);
    return slot < count && count <= NUM_READERS && load(header->write_uid) == writer &&
           load(header->read_uids[slot]) == reader;
  }

  bool valid_cursor(uint64_t cursor) const {
    const auto offset = static_cast<uint32_t>(cursor);
    return offset % 8 == 0 && offset + sizeof(int64_t) <= size;
  }

public:
  Attached() = default;
  Attached(const Attached &) = delete;
  Attached &operator=(const Attached &) = delete;

  ~Attached() {
    if (header) {
      if (owns_slot() && replace(header->read_uids[slot], reader, 0)) {
        store(header->read_valids[slot], 0);
        store(header->read_pointers[slot], 0);
        // Never shorten the list past a reader that joined after us.
        replace(header->num_readers, slot + 1, slot);
      }
      munmap(header, sizeof(*header) + size);
    }
    if (fd >= 0) close(fd);
  }

  // One reader per process that may read the queue: the telemetry collector, and
  // the feeds that other programs ask for. Their locks do not exclude each other.
  static bool claim(int fd, bool feed) {
    if (!feed) return flock(fd, LOCK_EX | LOCK_NB) == 0;
    struct flock first {};
    first.l_type = F_WRLCK;
    first.l_whence = SEEK_SET;
    first.l_len = 1;
    return fcntl(fd, F_OFD_SETLK, &first) == 0;
  }

  bool attach(const char *name, size_t queue_size, bool feed) {
#if !defined(__linux__) || !(defined(__x86_64__) || defined(__aarch64__))
    return false;
#else
    static_assert(std::atomic<uint64_t>::is_always_lock_free);
    static_assert(sizeof(msgq_header_t) == (3 + 3 * NUM_READERS) * sizeof(uint64_t));
    // On a device other readers need room to join without evicting everyone.
    const uint64_t spare = device_queue ? 2 : 0;
    const bool shared = device_queue && !std::getenv("OPENPILOT_PREFIX");
    const auto path = !device_queue ? test_directory() : shared ? "/dev/shm" : "/dev/shm/msgq_d";
    const auto file = shared ? "msgq_" + std::string(name) : std::string(name);
    struct sigaction action {};
    // A late notification can arrive even after close. Leave process-wide
    // signal policy to the collector, never replace or restore a handler here.
    if (path.empty() || strchr(name, '/') ||
        sigaction(SIGUSR2, nullptr, &action) != 0 || action.sa_handler == SIG_DFL) return false;
    const int dir = open(path.c_str(), O_DIRECTORY | O_NOFOLLOW | O_CLOEXEC);
    if (dir < 0) return false;
    struct stat info {};
    if (fstat(dir, &info) == 0 && (device_queue ? S_ISDIR(info.st_mode) : private_directory(info))) {
      fd = openat(dir, file.c_str(), O_RDWR | O_NOFOLLOW | O_NONBLOCK | O_CLOEXEC);
    }
    close(dir);
    // msgq only ever truncates a file to this same size, so a restarted
    // publisher cannot shorten the mapping.
    size = queue_size;
    if (fd < 0 || fstat(fd, &info) != 0 || !S_ISREG(info.st_mode) || info.st_uid != getuid() ||
        info.st_nlink != 1 || info.st_size != static_cast<off_t>(sizeof(*header) + size) ||
        !claim(fd, feed)) return false;
    auto mem = mmap(nullptr, sizeof(*header) + size, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    if (mem == MAP_FAILED) return false;
    header = static_cast<msgq_header_t *>(mem);
    writer = load(header->write_uid);
    const auto tid = static_cast<uint32_t>(writer);
    const auto count = load(header->num_readers);
    const auto cursor = load(header->write_pointer);
    if (!tid || stat(("/proc/" + std::to_string(tid)).c_str(), &info) != 0 || info.st_uid != getuid() ||
        count + spare >= NUM_READERS || load(header->read_uids[count]) != 0 || !valid_cursor(cursor)) return false;
    uint32_t nonce;
    if (getrandom(&nonce, sizeof(nonce), 0) != sizeof(nonce)) return false;
    reader = (uint64_t{nonce} << 32) | syscall(SYS_gettid);
    if (!replace(header->num_readers, count, count + 1)) return false;
    slot = count;
    if (!replace(header->read_uids[slot], 0, reader) || !owns_slot()) return false;
    store(header->read_pointers[slot], cursor);
    store(header->read_valids[slot], 1);
    return true;
#endif
  }

  // Read one record in queue order. Bound both the wrap marker and size before
  // copying. A replaced publisher or lost slot requires an explicit reattach.
  int read(uint32_t timeout_ms, uint8_t *bytes, size_t capacity) {
    if (!owns_slot()) return -1;
    auto &pointer = header->read_pointers[slot];
    auto &valid = header->read_valids[slot];
    if (timeout_ms && load(pointer) == load(header->write_pointer)) {
      if (poll(nullptr, 0, timeout_ms) < 0 && errno != EINTR) return -1;
    }
    if (!owns_slot() || !load(valid)) return -1;
    auto cursor = load(pointer);
    const auto end = load(header->write_pointer);
    if (cursor == end) return 0;
    if (!valid_cursor(cursor) || !valid_cursor(end)) return -1;
    auto data = reinterpret_cast<const char *>(header + 1);
    auto offset = static_cast<uint32_t>(cursor);
    auto length = [&] {
      return __atomic_load_n(reinterpret_cast<const int64_t *>(data + offset), __ATOMIC_SEQ_CST);
    };
    auto n = length();
    if (n == -1) {
      cursor = ((cursor >> 32) + 1) << 32;
      if (cursor == end) return 0;
      offset = 0;
      n = length();
    }
    if (n <= 0 || static_cast<uint64_t>(n) > size || !load(valid)) return -1;
    const auto next = cursor + sizeof(n) + ALIGN(n);
    if (!valid_cursor(next) || next > end) return -1;
    const bool copied = copy_frame(data + offset + sizeof(n), n, bytes, capacity);
    if (!owns_slot() || !load(valid)) return -1;
    store(pointer, next);
    return copied ? static_cast<int>(n) : -2;
  }
};
}  // namespace cw
