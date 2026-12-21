// Link the shim to a local receive double, without libmsgq or a publisher.
// The real queue's open/poll/close lifecycle is tested separately by spike.rs.
#include <cassert>
#include <cstring>
#include <fstream>
#include <iterator>
#include <memory>
#include <stdexcept>
#include <vector>

#include "cereal/gen/cpp/log.capnp.h"
#include "msgq/msgq.h"
#include "../crates/cereal-bridge/native/cw_shim.h"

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

int main() {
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
