// Use socketmaster's in-memory replay entry point. No sender or active vehicle.
#include <cassert>
#include <fstream>
#include <vector>

#include "cereal/messaging/messaging.h"
#include "../crates/cereal-bridge/native/probe.hpp"

int main() {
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
}
