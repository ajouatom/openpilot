#pragma once

#include <cerrno>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <string>
#include <string_view>
#include <sys/stat.h>
#include <unistd.h>

namespace cw {
// Even a subscriber creates shared memory and consumes a reader slot. Only
// accept the private directory created for a PC test, never the live namespace.
inline std::string test_directory() {
  if (access("/TICI", F_OK) == 0 || access("/AGNOS", F_OK) == 0) return {};
  const char *prefix = std::getenv("OPENPILOT_PREFIX");
  if (!prefix) return {};
  const std::string_view value(prefix);
  if (value.rfind("cw-test-", 0) != 0 || value.find('/') != value.npos) return {};
  return std::string("/dev/shm/msgq_") + prefix;
}

// Closed by default. The collector opens the vehicle's queues only through
// cw_select_device_queue, never by finding itself on a device.
inline bool device_queue = false;

// Same naming as msgq_new_queue. Any other prefix is not the vehicle's queue.
inline bool device_prefix() {
  const char *prefix = std::getenv("OPENPILOT_PREFIX");
  return !prefix || std::string_view(prefix) == "d";
}

inline bool private_directory(const struct stat &dir) {
  return S_ISDIR(dir.st_mode) && dir.st_uid == getuid() && !(dir.st_mode & 0077);
}

inline bool fresh_endpoint(std::string_view name) {
  const auto path = test_directory();
  if (path.empty() || name.find('/') != name.npos) return false;
  struct stat dir {};
  if (lstat(path.c_str(), &dir) != 0 || !private_directory(dir)) return false;
  // msgq_new_queue truncates its endpoint. Never reopen a file, even a symlink.
  struct stat endpoint {};
  return lstat((path + "/" + std::string(name)).c_str(), &endpoint) == -1 && errno == ENOENT;
}

inline bool copy_frame(const void *data, size_t size, uint8_t *dest, size_t capacity) noexcept {
  if (size > capacity) return false;
  std::memcpy(dest, data, size);
  return true;
}
}  // namespace cw
