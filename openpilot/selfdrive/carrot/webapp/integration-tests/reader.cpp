// Link the shim to a local receive double, without libmsgq or a publisher.
// The real queue's open/poll/close lifecycle is tested separately by spike.rs.
#include <cassert>
#include <csignal>
#include <cstring>
#include <fcntl.h>
#include <fstream>
#include <iterator>
#include <memory>
#include <stdexcept>
#include <sys/mman.h>
#include <vector>

#include "cereal/gen/cpp/log.capnp.h"
#include "cereal/services.h"
#include "msgq/msgq.h"
#include "../crates/cereal-bridge/native/cw_shim.h"
#include "../crates/cereal-bridge/native/probe.hpp"

static std::vector<char> frame;
static bool ready = false;
static bool fail = false;
static int outstanding = 0;

int msgq_new_queue(msgq_queue_t *, const char *, size_t) { return 0; }
void msgq_init_subscriber(msgq_queue_t *) {}
void msgq_close_queue(msgq_queue_t *) {}
int msgq_poll(msgq_pollitem_t *, size_t, int) { return ready; }
int msgq_msg_recv(msgq_msg_t *msg, msgq_queue_t *) {
  if (fail) throw std::runtime_error("simulated receive failure");
  msg->data = new char[frame.size()];
  msg->size = frame.size();
  ++outstanding;
  std::memcpy(msg->data, frame.data(), frame.size());
  return static_cast<int>(msg->size);
}
int msgq_msg_close(msgq_msg_t *msg) {
  delete[] msg->data;
  --outstanding;
  return 0;
}

static volatile sig_atomic_t notified = 0;
static void on_notification(int) { notified = 1; }

static void check_attach() {
  const char *name = "carState";
  const auto event = capnp::typeId<cereal::Event>();
  const auto size = services.at(name).queue_size;
  const auto bytes = sizeof(msgq_header_t) + size;
  const auto path = cw::test_directory() + "/" + name;
  const auto attach = [&] { return cw_attach(name, event); };
  const auto prior = std::signal(SIGUSR2, on_notification);
  assert(prior != SIG_ERR && cw::fresh_endpoint(name) && !attach());
  assert(symlink("controlsState", path.c_str()) == 0);
  assert(!attach() && unlink(path.c_str()) == 0);
  const int fd = open(path.c_str(), O_RDWR | O_CREAT | O_EXCL | O_NOFOLLOW, 0600);
  assert(fd >= 0 && !attach());
  struct stat info {};
  assert(fstat(fd, &info) == 0 && info.st_size == 0);
  // Only the test publisher sizes its own newly created file.
  assert(ftruncate(fd, bytes) == 0);
  auto *h = static_cast<msgq_header_t *>(mmap(nullptr, bytes, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0));
  assert(h != MAP_FAILED && !attach());
  h->write_uid = getpid();
  assert(!cw_open(name, event));
  const auto link_path = path + ".link";
  assert(link(path.c_str(), link_path.c_str()) == 0);
  assert(!attach() && unlink(link_path.c_str()) == 0);
  h->write_pointer = size;
  assert(!attach());
  h->write_pointer = 0;
  h->num_readers = NUM_READERS;
  h->read_uids[0] = 77;
  h->read_pointers[0] = 64;
  h->read_valids[0] = 1;
  const auto full = *h;
  assert(!attach() && std::memcmp(&full, h, sizeof(full)) == 0);
  h->num_readers = 1;
  const auto before = *h;
  assert(std::signal(SIGUSR2, SIG_DFL) == on_notification);
  assert(!attach() && std::signal(SIGUSR2, on_notification) == SIG_DFL);
  for (int i = 0; i < 1000; ++i) {
    auto *sub = attach();
    assert(sub && h->num_readers == 2 && h->read_uids[1] && !attach());
    cw_close(sub);
    assert(std::memcmp(&before, h, sizeof(before)) == 0);
  }
  auto *sub = attach();
  assert(sub && raise(SIGUSR2) == 0 && notified == 1);
  uint64_t stamp = 0;
  bool alive = false;
  uint8_t buffer[8] {};
  auto read = [&] { return cw_read(sub, 0, buffer, sizeof(buffer), &stamp, &alive); };
  assert(read() == 0 && !alive && !stamp);
  auto *data = reinterpret_cast<int64_t *>(h + 1);
  data[0] = 8;
  data[1] = 42;
  h->write_pointer = 16;
  assert(read() == 8 && buffer[0] == 42 && alive && stamp);
  data[2] = size;
  h->write_pointer = 32;
  assert(read() == -1);
  // Eviction must neither re-enrol us nor clear the replacement on close.
  h->read_uids[1] = 999;
  const auto replaced = *h;
  assert(read() == -1);
  cw_close(sub);
  assert(std::memcmp(&replaced, h, sizeof(replaced)) == 0);
  *h = before;
  h->write_pointer = size - 16;
  sub = attach();
  assert(sub);
  data[size / 8 - 2] = -1;
  h->write_pointer = (1ULL << 32) | 16;
  assert(read() == 8 && buffer[0] == 42 && h->read_pointers[1] == h->write_pointer);
  h->write_uid += 1ULL << 32;
  assert(read() == -1);
  cw_close(sub);
  assert(std::signal(SIGUSR2, prior) == on_notification);
  assert(munmap(h, bytes) == 0 && close(fd) == 0 && unlink(path.c_str()) == 0);
}

int main() {
  check_attach();
  for (const char *name : {"carState", "controlsState", "deviceState"}) {
    std::ifstream input(name, std::ios::binary);
    frame.assign(std::istreambuf_iterator<char>(input), {});
    assert(!frame.empty());
    std::vector<uint8_t> dest(frame.size());
    for (int i = 0; i < 1000; ++i) {
      std::unique_ptr<cw_subscription, decltype(&cw_close)> sub(
          cw_open(name, capnp::typeId<cereal::Event>()), cw_close);
      assert(sub);
      uint64_t stamp = 0;
      bool alive = false;
      auto poll = [&](size_t size) { return cw_read(sub.get(), 0, dest.data(), size, &stamp, &alive); };
      ready = true;
      assert(poll(dest.size() - 1) == -2 && outstanding == 0);
      fail = true;
      assert(poll(dest.size()) == -1);
      fail = false;
      assert(poll(dest.size()) == static_cast<int>(frame.size()) && outstanding == 0);
      assert(stamp > 0 && alive && !std::memcmp(dest.data(), frame.data(), frame.size()));
      ready = false;
      const auto previous = stamp;
      assert(poll(dest.size()) == 0 && stamp == previous);
    }
  }
}
