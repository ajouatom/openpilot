#include "shim.h"

#include <cerrno>
#include <deque>
#include <new>

#include "msgq/msgq.h"

struct IngestBus {
  // 큐는 옮기면 안 되므로 자리가 바뀌지 않는 deque 에 둔다.
  std::deque<msgq_queue_t> queues;
  msgq_msg_t message = {};

  ~IngestBus() {
    msgq_msg_close(&message);
    for (auto &queue : queues) msgq_close_queue(&queue);
  }
};

IngestBus *ingest_bus_open(const char *const *names, const size_t *sizes, size_t count) {
  auto *bus = new (std::nothrow) IngestBus();
  if (bus == nullptr) return nullptr;
  for (size_t i = 0; i < count; i++) {
    msgq_queue_t &queue = bus->queues.emplace_back();
    queue.mmap_p = nullptr;
    if (msgq_new_queue(&queue, names[i], sizes[i]) != 0) {
      const int reason = errno;
      delete bus;
      errno = reason;
      return nullptr;
    }
    msgq_init_subscriber(&queue);
    queue.read_conflate = true;
  }
  return bus;
}

void ingest_bus_close(IngestBus *bus) {
  delete bus;
}

bool ingest_bus_wait(IngestBus *bus, size_t index, int timeout_ms) {
  msgq_pollitem_t item = {&bus->queues[index], 0};
  return msgq_poll(&item, 1, timeout_ms) > 0;
}

const uint8_t *ingest_bus_receive(IngestBus *bus, size_t index, size_t *size) {
  msgq_msg_close(&bus->message);
  if (msgq_msg_recv(&bus->message, &bus->queues[index]) <= 0) return nullptr;
  *size = bus->message.size;
  return reinterpret_cast<const uint8_t *>(bus->message.data);
}
