#include "cw_shim.h"
#include "attached.hpp"

#include <memory>
#include <signal.h>
#ifdef __linux__
#include <sys/prctl.h>
#endif

#include "cereal/gen/cpp/log.capnp.h"
#include "cereal/services.h"
#include "common/timing.h"
#include "msgq/msgq.h"

int cw_prepare_collector(void) {
  // Notifications can outlive a reader slot. Ignore them for the child's lifetime.
  struct sigaction action {};
  action.sa_handler = SIG_IGN;
  sigemptyset(&action.sa_mask);
  return sigaction(SIGUSR2, &action, nullptr);
}

int cw_end_with_parent(void) {
#ifdef __linux__
  return prctl(PR_SET_PDEATHSIG, SIGTERM);
#else
  return -1;
#endif
}

int cw_select_device_queue(void) {
  if (access("/TICI", F_OK) != 0 || access("/AGNOS", F_OK) != 0 || !cw::device_prefix()) return -1;
  cw::device_queue = true;
  return 0;
}

// The existing SubMaster decodes before handing out a reader. Use its msgq
// backend directly to retain the wire bytes and apply bounded decoding in Rust.
struct cw_subscription {
  msgq_queue_t queue{};
  std::unique_ptr<cw::Attached> attached;
  uint64_t last_ns = 0;
  uint64_t stale_ns = 0;
  ~cw_subscription() { if (!attached) msgq_close_queue(&queue); }
};

static cw_subscription *subscribe(const char *name, uint64_t event_type, bool existing) try {
  if (!name || event_type != capnp::typeId<cereal::Event>()) return nullptr;
  const auto found = services.find(name);
  if (found == services.end()) return nullptr;
  const std::string_view service(name);
  // Both sources are declared at 0 Hz. Never divide by their nominal rate.
  const bool irregular = service == "uiDebug" || service == "carrotMan";
  if (!irregular && found->second.frequency <= 0) return nullptr;
  auto sub = std::make_unique<cw_subscription>();
  if (existing) {
    if (!irregular && service != "selfdriveState" &&
        service != "carState" && service != "controlsState" && service != "deviceState" &&
        service != "modelV2" && service != "radarState" && service != "carControl" &&
        service != "longitudinalPlan" && service != "roadCameraState" && service != "liveCalibration" && service != "managerState" &&
        service != "accelerometer" &&
        service != "carrotNavi" && service != "carrotNaviMedia" &&
        service != "livestreamRoadEncodeData" && service != "qRoadEncodeData" &&
        service != "livestreamDriverEncodeData" && service != "pandaStates") return nullptr;
    sub->attached = std::make_unique<cw::Attached>();
    if (!sub->attached->attach(name, found->second.queue_size)) return nullptr;
  } else {
    if (!cw::fresh_endpoint(name) || msgq_new_queue(&sub->queue, name, found->second.queue_size) != 0) return nullptr;
    msgq_init_subscriber(&sub->queue);
    sub->queue.read_conflate = true;
  }
  // Match the ten-period liveness window used by socketmaster.
  sub->stale_ns = irregular ? 1'000'000'000ULL : static_cast<uint64_t>(10e9 / found->second.frequency);
  return sub.release();
} catch (...) {
  return nullptr;
}

cw_subscription *cw_open(const char *name, uint64_t event_type) {
  return subscribe(name, event_type, false);
}

cw_subscription *cw_attach(const char *name, uint64_t event_type) {
  return subscribe(name, event_type, true);
}

static int read_fresh(cw_subscription *sub, uint32_t timeout_ms, uint8_t *bytes, size_t capacity) {
  msgq_pollitem_t item{&sub->queue, 0};
  const int ready = msgq_poll(&item, 1, static_cast<int>(timeout_ms));
  if (ready < 0) return -1;
  msgq_msg_t msg{};
  const int size = ready ? msgq_msg_recv(&msg, &sub->queue) : 0;
  if (size < 0) return -1;
  if (size > 0) {
    std::unique_ptr<msgq_msg_t, decltype(&msgq_msg_close)> guard(&msg, msgq_msg_close);
    if (!msg.data || static_cast<size_t>(size) != msg.size) return -1;
    if (!cw::copy_frame(msg.data, msg.size, bytes, capacity)) return -2;
  }
  return size;
}

int cw_read(cw_subscription *sub, uint32_t timeout_ms, uint8_t *bytes, size_t capacity,
            uint64_t *received_ns, bool *alive) try {
  if (!sub || !bytes || !received_ns || !alive || timeout_ms > 1000) return -1;
  const auto size = sub->attached ? sub->attached->read(timeout_ms, bytes, capacity)
                                  : read_fresh(sub, timeout_ms, bytes, capacity);
  if (size < 0) return size;
  const auto now = nanos_since_boot();
  if (size > 0) sub->last_ns = now;
  *received_ns = sub->last_ns;
  *alive = sub->last_ns != 0 && now - sub->last_ns < sub->stale_ns;
  return size;
} catch (...) {
  return -1;
}

void cw_close(cw_subscription *sub) { delete sub; }
