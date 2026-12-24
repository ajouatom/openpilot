// Prepare local fixtures for socketmaster and the stock PC replay tool.
#include <cassert>
#include <fstream>
#include <vector>

#include "cereal/messaging/messaging.h"
#include "../crates/cereal-bridge/native/probe.hpp"

int main(int argc, char **argv) {
  if (argc != 2) return 1;
  const std::vector<const char *> names{"carState", "controlsState", "deviceState"};
  for (const char *name : names) {
    if (!cw::fresh_endpoint(name)) return 1;
  }
  SubMaster replay(names);
  MessageBuilder car, controls, device;
  car.initEvent().initCarState().setVEgo(12.5f);
  controls.initEvent().initControlsState().setCurvature(-0.125f);
  device.initEvent().initDeviceState().setFreeSpacePercent(37.5f);
  replay.update_msgs(nanos_since_boot(), {
      {"carState", car.getRoot<cereal::Event>().asReader()},
      {"controlsState", controls.getRoot<cereal::Event>().asReader()},
      {"deviceState", device.getRoot<cereal::Event>().asReader()},
  });
  for (const char *name : names) {
    assert(replay.updated(name) && replay.alive(name) && replay.valid(name));
    std::vector<uint8_t> frame;
    {
      MessageBuilder copy;
      copy.setRoot(replay[name]);
      auto bytes = copy.toBytes();
      frame.resize(bytes.size());
      if (cw::copy_frame(bytes.begin(), bytes.size(), frame.data(), frame.size() - 1)) return 2;
      if (!cw::copy_frame(bytes.begin(), bytes.size(), frame.data(), frame.size())) return 3;
    }
    std::ofstream output(name, std::ios::binary);
    output.exceptions(std::ios::failbit | std::ios::badbit);
    output.write(reinterpret_cast<const char *>(frame.data()), frame.size());
    output.close();
  }

  // Only these three synthetic events. In particular no CarParams, cameras or commands.
  // Replay resets reader slots on startup. Repeat at service cadence so readers
  // can rejoin before the final, valid sample even if early frames are skipped.
  std::ofstream log(argv[1], std::ios::binary);
  log.exceptions(std::ios::failbit | std::ios::badbit);
  for (int tick = 0; tick <= 200; ++tick) {
    for (auto *message : {&car, &controls, &device}) {
      if (message == &device && tick % 50 != 0) continue;
      auto event = message->getRoot<cereal::Event>();
      event.setLogMonoTime(1'000'000'000ULL + tick * 10'000'000ULL);
      event.setValid(tick == 200);
      auto bytes = message->toBytes();
      log.write(reinterpret_cast<const char *>(bytes.begin()), bytes.size());
    }
  }
  log.close();
}
