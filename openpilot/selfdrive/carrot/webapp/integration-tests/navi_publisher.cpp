// PC-only synthetic Carrot Navi writer for private msgq integration tests.
#include <array>
#include <cstdint>
#include <iostream>
#include <fstream>
#include <string>

#include "cereal/messaging/messaging.h"
#include "cereal/services.h"
#include "msgq/msgq.h"
#include "../crates/cereal-bridge/native/probe.hpp"

namespace {
// FFmpeg lavfi drawbox + libx264, constrained baseline, 160x96 at 10 fps.
// A white marker moves up a teal route. Keep the Annex B SPS/PPS separate
// from the repeating IDR, P, P access units, as on the producer's wire.
constexpr uint8_t kConfig[] = {
  0x00, 0x00, 0x00, 0x01, 0x67, 0x42, 0xc0, 0x1e, 0xda, 0x0a, 0x36, 0xc0, 0x44, 0x00, 0x00, 0x03,
  0x00, 0x04, 0x00, 0x00, 0x03, 0x00, 0x52, 0x3c, 0x58, 0xba, 0x80, 0x00, 0x00, 0x00, 0x01, 0x68,
  0xce, 0x0f, 0xc8,
};
constexpr uint8_t kIdr[] = {
  0x00, 0x00, 0x00, 0x01, 0x65, 0x88, 0x84, 0x04, 0xbf, 0xff, 0xff, 0x04, 0x51, 0x40, 0x00, 0x47,
  0x97, 0xc7, 0x00, 0x01, 0x05, 0x88, 0xe0, 0x00, 0x21, 0x07, 0x27, 0x27, 0x27, 0x27, 0xe1, 0xff,
  0xf8, 0x22, 0x8a, 0x00, 0x02, 0x23, 0xde, 0x38, 0x63, 0x80, 0x00, 0x80, 0xf7, 0xff, 0xff, 0x04,
  0x51, 0x40, 0x00, 0x44, 0x7f, 0xc7, 0x06, 0x38, 0x00, 0x08, 0x10, 0xc9, 0xc9, 0xc9, 0xf1, 0xff,
  0xfe, 0x08, 0xa2, 0x80, 0x00, 0x8e, 0xf7, 0x8e, 0x00, 0x02, 0x05, 0xd1, 0xc0, 0x00, 0x4e, 0xbe,
  0xd6, 0xd6, 0xd6, 0xd6, 0xd7, 0x10, 0x08, 0x07, 0xfe, 0xc1, 0x14, 0x50, 0x00, 0x10, 0x1e, 0xf1,
  0xc3, 0x1c, 0x00, 0x04, 0x07, 0xad, 0x6d, 0x6d, 0x7f, 0xff, 0xf8, 0x22, 0x8a, 0x00, 0x02, 0x3b,
  0xfe, 0x38, 0x00, 0x08, 0x17, 0xc7, 0x00, 0x01, 0x3a, 0xeb, 0x5b, 0x5b, 0x5b, 0x5a, 0x7e, 0x18,
  0x07, 0xfe, 0xc1, 0x14, 0x50, 0x00, 0x11, 0x1f, 0xf1, 0xc1, 0x8e, 0x00, 0x02, 0x04, 0x36, 0xb6,
  0xb6, 0xb5, 0xd7, 0x5d, 0x75, 0xd3, 0xd3, 0xd7, 0x5d, 0x75, 0xd7, 0x5d, 0x75, 0xe0, 0x1f, 0xff,
  0xa0, 0x45, 0x14, 0x00, 0x04, 0xb7, 0xbc, 0x70, 0x00, 0x10, 0x59, 0x8e, 0x00, 0x02, 0x10, 0x54,
  0xf5, 0xd7, 0x5d, 0x75, 0xd7, 0x5d, 0x78, 0x80, 0x40, 0x3f, 0xf4, 0x08, 0xa2, 0x80, 0x00, 0x82,
  0xff, 0x8e, 0x00, 0x02, 0x05, 0xd1, 0xc0, 0x00, 0x4e, 0xbe, 0x9e, 0xba, 0xeb, 0xc0,
};
constexpr uint8_t kDelta1[] = {
  0x00, 0x00, 0x00, 0x01, 0x41, 0x9a, 0x20, 0x3f, 0xc1, 0x26, 0x02, 0x02, 0x28, 0xbf, 0xff, 0x1f,
};
constexpr uint8_t kDelta2[] = {
  0x00, 0x00, 0x00, 0x01, 0x41, 0x9a, 0x40, 0x12, 0xf0, 0xd6, 0x02, 0x02, 0x28, 0xbf, 0xff, 0x0c,
  0xc0,
};

// Independent 64x16 monochrome PNG of a left turn arrow.
constexpr uint8_t kOverlay[] = {
  0x89, 0x50, 0x4e, 0x47, 0x0d, 0x0a, 0x1a, 0x0a, 0x00, 0x00, 0x00, 0x0d, 0x49, 0x48, 0x44, 0x52,
  0x00, 0x00, 0x00, 0x40, 0x00, 0x00, 0x00, 0x10, 0x01, 0x00, 0x00, 0x00, 0x00, 0x8e, 0x9c, 0x44,
  0x84, 0x00, 0x00, 0x00, 0x09, 0x70, 0x48, 0x59, 0x73, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00,
  0x01, 0x00, 0x4f, 0x25, 0xc4, 0xd6, 0x00, 0x00, 0x00, 0x2f, 0x49, 0x44, 0x41, 0x54, 0x78, 0x9c,
  0x63, 0x60, 0x40, 0x80, 0x3f, 0x50, 0x9a, 0x11, 0xc6, 0x60, 0x86, 0x31, 0xd8, 0x61, 0x0c, 0x7e,
  0x18, 0x43, 0xfe, 0x3f, 0x08, 0x00, 0x19, 0xf6, 0x30, 0x46, 0x3d, 0x86, 0x08, 0x5c, 0x0d, 0x3f,
  0x86, 0x39, 0xcc, 0x18, 0x76, 0x41, 0x6d, 0x07, 0x00, 0x91, 0x1e, 0x24, 0x2f, 0x8f, 0x3b, 0x41,
  0xf8, 0x00, 0x00, 0x00, 0x00, 0x49, 0x45, 0x4e, 0x44, 0xae, 0x42, 0x60, 0x82,
};

bool send_message(msgq_queue_t &queue, MessageBuilder &message) {
  auto bytes = message.toBytes();
  msgq_msg_t frame{bytes.size(), reinterpret_cast<char *>(bytes.begin())};
  return msgq_msg_send(&frame, &queue) == static_cast<int>(frame.size);
}

struct Session {
  std::string id;
  uint64_t generation = 0;
  uint64_t map_sequence = 0;
  uint64_t image_sequence = 0;
  uint64_t source_ms = 0;
  size_t frame_index = 0;
  bool needs_config = true;

  bool state(msgq_queue_t &queue, bool connected) {
    MessageBuilder message;
    auto event = message.initEvent();
    auto state = event.initCarrotNavi();
    state.setSchemaVersion(1);
    state.setSessionId(id.c_str());
    state.setGeneration(++generation);
    state.setPublishMonoTimeNanos(event.getLogMonoTime());
    state.setConnected(connected);
    auto status = state.initNavigationStatus();
    status.setMode(connected ? "guiding" : "idle");
    if (!connected) {
      needs_config = true;
      return send_message(queue, message);
    }
    auto mark_present = [&](auto item) {
      auto meta = item.initMeta();
      meta.setPresent(true);
      meta.setSequence(generation);
      meta.setSourceTimestampMillis(source_ms);
      meta.setReceivedMonoTimeNanos(event.getLogMonoTime());
    };
    mark_present(status);
    status.setGuidanceActive(true);
    status.setRoutePresent(true);
    auto vehicle = state.initVehicle();
    mark_present(vehicle);
    vehicle.setRoadName("Fixture Road");
    vehicle.setSpeedKph(42);
    auto speed = state.initSpeed();
    mark_present(speed);
    speed.setCurrentKph(42);
    speed.setRoadLimitValid(true);
    speed.setRoadLimitKph(60);
    auto guidance = state.initGuidanceCurrent();
    mark_present(guidance);
    guidance.setTurnType(12);
    guidance.setMainText("Turn left");
    guidance.setRoadName("Bridge Road");
    guidance.setDistanceM(320);
    auto route = state.initRoute();
    mark_present(route);
    route.setRemainingDistanceM(2400);
    route.setRemainingTimeSec(300);
    route.setTotalDistanceM(2400);
    return send_message(queue, message);
  }

  enum Type : uint8_t { Image = 1, Config = 2, Frame = 3, Clear = 4 };

  bool media(msgq_queue_t &queue, Type type, bool image, capnp::Data::Reader payload = {}) {
    MessageBuilder message;
    auto event = message.initEvent();
    auto media = event.initCarrotNaviMedia();
    media.setSchemaVersion(1);
    media.setSessionId(id.c_str());
    media.setKind(image ? "image" : "render");
    media.setName(image ? "tbt_current_compact" : "map_main");
    media.setSequence(image ? ++image_sequence : ++map_sequence);
    media.setSourceTimestampMillis(source_ms);
    media.setReceivedMonoTimeNanos(event.getLogMonoTime());
    media.setMessageType(type);
    media.setPresent(type != Clear);
    if (type == Clear) {
      media.setFormatOrReason(2);
      media.setReason("cleared");
    } else {
      media.setFormatOrReason(image ? 1 : 3);  // PNG or Annex B
      media.setWidth(image ? 64 : 160);
      media.setHeight(image ? 16 : 96);
      media.setFlags(type != Frame || frame_index == 0 ? 1 : 0);
      media.setPayload(payload);
    }
    return send_message(queue, message);
  }

  bool live(msgq_queue_t &queue) {
    const capnp::Data::Reader frames[] = {{kIdr, sizeof(kIdr)}, {kDelta1, sizeof(kDelta1)}, {kDelta2, sizeof(kDelta2)}};
    if (needs_config) {
      if (!media(queue, Config, false, {kConfig, sizeof(kConfig)})) return false;
      needs_config = false;
      frame_index = 0;
    }
    if (!media(queue, Frame, false, frames[frame_index]) ||
        !media(queue, Image, true, {kOverlay, sizeof(kOverlay)})) return false;
    frame_index = (frame_index + 1) % std::size(frames);
    return true;
  }
};
}  // namespace

int main() {
  constexpr std::array names{"carrotNavi", "carrotNaviMedia"};
  std::array<msgq_queue_t, names.size()> queues{};
  for (auto name : names) {
    if (!cw::fresh_endpoint(name)) return 1;
  }
  for (size_t i = 0; i < names.size(); ++i) {
    if (msgq_new_queue(&queues[i], names[i], services.at(names[i]).queue_size) != 0) return 1;
    msgq_init_publisher(&queues[i]);
  }
  auto &[state, media] = queues;
  std::string request;
  unsigned session_number = 1;
  Session session{"fixture-1"};
  std::cout << "ready" << std::endl;
  for (std::string command; std::getline(std::cin, command);) {
    if (command == "slots") {
      std::cout << state.num_readers->load() << ' ' << media.num_readers->load() << std::endl;
      continue;
    }
    if (command == "reset") {
      session = Session{"fixture-" + std::to_string(++session_number)};
      command = "live";
    }
    session.source_ms += 100;
    if (command == "clear") {
      if (!session.media(media, Session::Clear, false) || !session.media(media, Session::Clear, true)) return 2;
      session.needs_config = true;
    } else {
      if (command != "state" && command != "live" && command != "offline") return 3;
      // As on the device, respond to a fresh subscriber, including after a
      // state gap. The media queue may be consumed before its matching state.
      std::string next;
      if (std::ifstream("params/d/CarrotNaviWebBootstrapRequest") >> next && next != request) {
        request = next;
        session.needs_config = true;
      }
      if (command == "live" && !session.live(media)) return 2;
      if (!session.state(state, command != "offline")) return 2;
    }
    std::cout << "ok" << std::endl;
  }
  for (auto &queue : queues) msgq_close_queue(&queue);
}
