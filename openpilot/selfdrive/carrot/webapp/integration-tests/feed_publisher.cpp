// PC-only writer for private msgq integration tests. It publishes the events that
// arrive on stdin as `u8 name length, name, u32 size, bytes`, and answers each with
// how many readers its queue has. Without bytes it only answers.
#include <cstdint>
#include <iostream>
#include <map>
#include <string>
#include <vector>

#include "cereal/services.h"
#include "msgq/msgq.h"
#include "../crates/cereal-bridge/native/probe.hpp"

int main() {
  std::map<std::string, msgq_queue_t> queues;
  for (int length; (length = std::cin.get()) != EOF;) {
    std::string name(length, '\0');
    uint32_t size = 0;
    std::cin.read(name.data(), length);
    std::cin.read(reinterpret_cast<char *>(&size), sizeof(size));
    std::vector<char> bytes(size);
    if (!std::cin.read(bytes.data(), size)) return 1;
    const auto known = services.find(name);
    if (known == services.end()) return 2;
    auto [found, fresh] = queues.try_emplace(name);
    auto &queue = found->second;
    if (fresh) {
      if (!cw::fresh_endpoint(name) || msgq_new_queue(&queue, name.c_str(), known->second.queue_size) != 0) return 3;
      msgq_init_publisher(&queue);
    }
    if (size) {
      msgq_msg_t frame{bytes.size(), bytes.data()};
      if (msgq_msg_send(&frame, &queue) != static_cast<int>(size)) return 4;
    }
    std::cout.put(static_cast<char>(queue.num_readers->load())).flush();
  }
}
