#include "cw_shim.h"
#include "probe.hpp"

#include <memory>

#include "cereal/gen/cpp/log.capnp.h"
#include "cereal/services.h"
#include "common/timing.h"
#include "msgq/msgq.h"

// The existing SubMaster decodes before handing out a reader. Use its msgq
// backend directly to retain the wire bytes and apply bounded decoding in Rust.
struct cw_subscription {
  msgq_queue_t queue{};
  uint64_t last_ns = 0;
  uint64_t stale_ns = 0;
  ~cw_subscription() { msgq_close_queue(&queue); }
};

cw_subscription *cw_open(const char *name, uint64_t event_type) try {
  if (!name || !cw::fresh_endpoint(name) || event_type != capnp::typeId<cereal::Event>()) return nullptr;
  const auto found = services.find(name);
  if (found == services.end() || found->second.frequency <= 0) return nullptr;
  auto sub = std::make_unique<cw_subscription>();
  if (msgq_new_queue(&sub->queue, name, found->second.queue_size) != 0) return nullptr;
  msgq_init_subscriber(&sub->queue);
  sub->queue.read_conflate = true;
  // Match the ten-period liveness window used by socketmaster.
  sub->stale_ns = static_cast<uint64_t>(10e9 / found->second.frequency);
  return sub.release();
} catch (...) {
  return nullptr;
}

int cw_read(cw_subscription *sub, uint32_t timeout_ms, uint8_t *bytes, size_t capacity,
            uint64_t *received_ns, bool *alive) try {
  if (!sub || !bytes || !received_ns || !alive || timeout_ms > 1000) return -1;
  msgq_pollitem_t item{&sub->queue, 0};
  const int ready = msgq_poll(&item, 1, static_cast<int>(timeout_ms));
  if (ready < 0) return -1;
  msgq_msg_t msg{};
  const int size = ready ? msgq_msg_recv(&msg, &sub->queue) : 0;
  if (size < 0) return -1;
  const auto now = nanos_since_boot();
  if (size > 0) {
    std::unique_ptr<msgq_msg_t, decltype(&msgq_msg_close)> guard(&msg, msgq_msg_close);
    if (!msg.data || static_cast<size_t>(size) != msg.size) return -1;
    if (!cw::copy_frame(msg.data, msg.size, bytes, capacity)) return -2;
    sub->last_ns = now;
  }
  *received_ns = sub->last_ns;
  *alive = sub->last_ns != 0 && now - sub->last_ns < sub->stale_ns;
  return size;
} catch (...) {
  return -1;
}

void cw_close(cw_subscription *sub) { delete sub; }
