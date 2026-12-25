#include "shim.h"

#include <algorithm>
#include <cerrno>
#include <csignal>
#include <ctime>
#include <deque>
#include <new>
#include <sys/syscall.h>
#include <unistd.h>

#include "msgq/msgq.h"
#include "wakeup.h"

#ifndef SYS_tkill
#error "tkill 이 없으면 msgq 가 kill 을 써서 0 번이 프로세스 묶음 전체를 뜻하게 된다"
#endif

namespace {

// 보내는 쪽은 구독 번호의 아래 32비트를 스레드 번호로 보고 SIGUSR2 를 보낸다.
// 0 번 스레드는 없으므로 이 자리가 0 이면 보내도 아무도 깨지 않는다.
constexpr uint64_t THREAD_BITS = 0xFFFFFFFF;

void rename_reader(msgq_queue_t &queue, uint64_t uid) {
  // 0 은 msgq 에서 빈자리를 뜻한다.
  if (uid == 0 || uid == queue.read_uid_local) return;
  uint64_t held = queue.read_uid_local;
  // 그새 자리를 잃었으면 남의 것일 수 있어 건드리지 않는다. msgq 가 다음에 읽을 때 다시 구독한다.
  if (queue.read_uids[queue.reader_id]->compare_exchange_strong(held, uid)) {
    queue.read_uid_local = uid;
  }
}

timespec until(const timespec &deadline) {
  timespec now = {};
  clock_gettime(CLOCK_MONOTONIC, &now);
  const int64_t left = (deadline.tv_sec - now.tv_sec) * 1000000000LL + (deadline.tv_nsec - now.tv_nsec);
  return {std::max<int64_t>(left, 0) / 1000000000LL, std::max<int64_t>(left, 0) % 1000000000LL};
}

}  // namespace

struct IngestBus {
  // 메시지가 온 것을 확인하고 잠들기 전에 온 신호도 놓치지 않게 늘 막아 두고 직접 꺼낸다.
  WakeupMask mask{SIG_BLOCK};
  const uint64_t thread = static_cast<uint64_t>(syscall(SYS_gettid));
  // 큐는 옮기면 안 되므로 자리가 바뀌지 않는 deque 에 둔다.
  std::deque<msgq_queue_t> queues;
  // 신호를 받는 단 하나의 구독.
  const msgq_queue_t *awaited = nullptr;
  msgq_msg_t message = {};

  // msgq 가 다시 구독하면 번호가 새로 매겨지므로 읽을 때마다 맞춘다.
  void settle(msgq_queue_t &queue) {
    const uint64_t name = queue.read_uid_local & ~THREAD_BITS;
    rename_reader(queue, &queue == awaited ? name | thread : name);
  }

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
    bus->settle(queue);
  }
  return bus;
}

void ingest_bus_close(IngestBus *bus) {
  delete bus;
}

void ingest_bus_leave(IngestBus *bus) {
  for (msgq_queue_t &queue : bus->queues) {
    uint64_t held = queue.read_uid_local;
    // 이미 내보내졌으면 그 자리는 남의 것이다.
    if (!queue.read_uids[queue.reader_id]->compare_exchange_strong(held, 0)) continue;
    uint64_t count = queue.reader_id + 1;
    queue.num_readers->compare_exchange_strong(count, count - 1);
  }
}

bool ingest_bus_wait(IngestBus *bus, size_t index, int timeout_ms) {
  msgq_queue_t &queue = bus->queues[index];
  if (bus->awaited != &queue) {
    bus->awaited = &queue;
    for (auto &each : bus->queues) bus->settle(each);
  }
  timespec deadline = {};
  clock_gettime(CLOCK_MONOTONIC, &deadline);
  deadline.tv_sec += timeout_ms / 1000;
  deadline.tv_nsec += (timeout_ms % 1000) * 1000000L;
  const sigset_t wakeup = wakeup_signal();
  while (msgq_msg_ready(&queue) == 0) {
    const timespec left = until(deadline);
    if (left.tv_sec == 0 && left.tv_nsec == 0) return false;
    // 보내는 쪽이 다시 켜지며 구독을 지울 때는 신호가 없다. 제한 시간 뒤에 다시 구독한다.
    // 카메라의 새 영상도 이 신호로 깨우므로 깬 까닭은 큐를 보고 안다.
    sigtimedwait(&wakeup, nullptr, &left);
  }
  return true;
}

const uint8_t *ingest_bus_receive(IngestBus *bus, size_t index, size_t *size) {
  msgq_queue_t &queue = bus->queues[index];
  msgq_msg_close(&bus->message);
  const int received = msgq_msg_recv(&bus->message, &queue);
  bus->settle(queue);
  if (received <= 0) return nullptr;
  *size = bus->message.size;
  return reinterpret_cast<const uint8_t *>(bus->message.data);
}
