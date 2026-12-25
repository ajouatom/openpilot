// PC-only, synthetic writer for the isolated receiver/browser test.
#include <array>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

#include "cereal/messaging/messaging.h"
#include "cereal/services.h"
#include "msgq/msgq.h"
#include "../crates/cereal-bridge/native/probe.hpp"

// A straight, flat road seen from camera height, 0 to 120 m ahead.
void fill_line(cereal::XYZTData::Builder line, float y, float z) {
  constexpr int count = 33;
  auto xs = line.initX(count), ys = line.initY(count), zs = line.initZ(count);
  for (int i = 0; i < count; ++i) {
    xs.set(i, 120.0f * i * i / ((count - 1) * (count - 1)));
    ys.set(i, y);
    zs.set(i, z);
  }
}

using Bytes = std::vector<capnp::byte>;

// A byte count in network order in front of each part.
Bytes read_part(std::istream &file) {
  std::array<unsigned char, 4> size{};
  if (!file.read(reinterpret_cast<char *>(size.data()), size.size())) return {};
  Bytes part(size[0] << 24 | size[1] << 16 | size[2] << 8 | size[3]);
  file.read(reinterpret_cast<char *>(part.data()), part.size());
  return part;
}

// A camera as its encoder publishes it. The file repeats from its first,
// complete picture. Only complete pictures have a configuration.
class Video {
public:
  explicit Video(const char *name, bool cabin = false) : name(name), cabin(cabin) {}

  bool open(const std::string &path) {
    std::ifstream file(path, std::ios::binary);
    for (;;) {
      auto config = read_part(file);
      auto data = read_part(file);
      if (data.empty()) break;
      pictures.emplace_back(std::move(config), std::move(data));
    }
    if (pictures.empty() || !cw::fresh_endpoint(name) ||
        msgq_new_queue(&queue, name, services.at(name).queue_size) != 0) return false;
    msgq_init_publisher(&queue);
    return true;
  }

  bool send(uint32_t frame) {
    auto &[config, data] = pictures[count % pictures.size()];
    MessageBuilder message;
    auto event = message.initEvent();
    auto video = cabin ? event.initLivestreamDriverEncodeData() : event.initLivestreamRoadEncodeData();
    auto index = video.initIdx();
    index.setFrameId(frame);
    index.setEncodeId(count++);
    index.setFlags(config.empty() ? 0 : 0x8);
    video.setHeader(kj::arrayPtr(config.data(), config.size()));
    video.setData(kj::arrayPtr(data.data(), data.size()));
    video.setWidth(964);
    video.setHeight(604);
    auto bytes = message.toBytes();
    msgq_msg_t out{bytes.size(), reinterpret_cast<char *>(bytes.begin())};
    return msgq_msg_send(&out, &queue) == static_cast<int>(out.size);
  }

  uint64_t readers() const { return queue.num_readers->load(); }
  void close() { if (!pictures.empty()) msgq_close_queue(&queue); }

private:
  const char *name;
  bool cabin;
  std::vector<std::pair<Bytes, Bytes>> pictures;
  msgq_queue_t queue{};
  uint32_t count = 0;
};

int main() {
  constexpr std::array names{"carState", "controlsState", "deviceState", "roadCameraState",
                             "liveCalibration", "uiDebug", "selfdriveState", "carrotMan",
                             "modelV2", "radarState", "carControl", "longitudinalPlan",
                             "accelerometer"};
  std::array<msgq_queue_t, names.size()> queues{};
  for (auto name : names) {
    if (!cw::fresh_endpoint(name)) return 1;
  }
  for (size_t i = 0; i < queues.size(); ++i) {
    auto name = names[i];
    if (msgq_new_queue(&queues[i], name, services.at(name).queue_size) != 0) return 1;
    msgq_init_publisher(&queues[i]);
  }
  // The heartbeat is a request of its own, so its readers are counted apart.
  constexpr auto manager_name = "managerState";
  msgq_queue_t manager{};
  if (!cw::fresh_endpoint(manager_name) ||
      msgq_new_queue(&manager, manager_name, services.at(manager_name).queue_size) != 0) return 1;
  msgq_init_publisher(&manager);
  std::cout << "ready" << std::endl;
  uint64_t stamp = 0;
  // The camera exposure that the readings belong to.
  uint32_t exposure = 42;
  Video video("livestreamRoadEncodeData");
  Video cabin("livestreamDriverEncodeData", true);
  // Opened with the driver camera, whose reader also watches the ignition.
  constexpr auto panda_name = "pandaStates";
  msgq_queue_t panda{};
  for (std::string command; std::getline(std::cin, command);) {
    if (command == "slots") {
      for (auto &q : queues) std::cout << q.num_readers->load() << ' ';
      std::cout << std::endl;
      continue;
    }
    if (command == "manager") {
      std::cout << manager.num_readers->load() << std::endl;
      continue;
    }
    if (command.rfind("video ", 0) == 0) {
      if (!video.open(command.substr(6))) return 4;
      std::cout << "ready" << std::endl;
      continue;
    }
    if (command.rfind("cabin ", 0) == 0) {
      if (!cw::fresh_endpoint(panda_name) ||
          msgq_new_queue(&panda, panda_name, services.at(panda_name).queue_size) != 0) return 1;
      msgq_init_publisher(&panda);
      if (!cabin.open(command.substr(6))) return 4;
      std::cout << "ready" << std::endl;
      continue;
    }
    if (command == "cabin-viewers") {
      std::cout << cabin.readers() << ' ' << panda.num_readers->load() << std::endl;
      continue;
    }
    // One picture of a parked car, or of one that is switched on.
    if (command == "parked" || command == "ignition") {
      MessageBuilder message;
      auto state = message.initEvent().initPandaStates(1)[0];
      state.setPandaType(cereal::PandaState::PandaType::TRES);
      state.setIgnitionLine(command == "ignition");
      auto bytes = message.toBytes();
      msgq_msg_t out{bytes.size(), reinterpret_cast<char *>(bytes.begin())};
      if (msgq_msg_send(&out, &panda) != static_cast<int>(out.size) || !cabin.send(++exposure)) return 4;
      std::cout << "sent" << std::endl;
      continue;
    }
    if (command == "viewers") {
      std::cout << video.readers() << std::endl;
      continue;
    }
    // One picture and the readings of the same exposure.
    if (command == "exposure") {
      if (!video.send(++exposure)) return 4;
      command = "live";
    }
    if (command.rfind("reap ", 0) == 0) {
      // Only the fixture owner may reset its private queues after the supervisor
      // has reaped a killed collector. Refuse if any other reader is present.
      const auto pid = std::stoul(command.substr(5));
      for (const auto &q : queues) {
        if (*q.write_uid != q.write_uid_local || *q.num_readers != 1 ||
            static_cast<uint32_t>(q.read_uids[0]->load()) != pid) return 3;
      }
      const auto watching = manager.num_readers->load();
      if (watching > 1 || (watching && static_cast<uint32_t>(manager.read_uids[0]->load()) != pid)) return 3;
      for (auto &q : queues) msgq_init_publisher(&q);
      msgq_init_publisher(&manager);
      std::cout << "reclaimed" << std::endl;
      continue;
    }
    if (command != "duplicate") stamp = nanos_since_boot();
    if (command == "old") stamp -= 6'000'000'000ULL;
    if (command == "future") stamp += 60'000'000'000ULL;
    for (size_t i = 0; i < queues.size(); ++i) {
      MessageBuilder message;
      auto event = message.initEvent();
      event.setLogMonoTime(stamp);
      event.setValid(command != "invalid");
      const bool stopped = command == "zero";
      if (i == 0) {
        auto car = event.initCarState();
        car.setCanValid(event.getValid());
        car.setVEgo(stopped ? 0.0f : 12.5f);
        car.setAEgo(stopped ? 0.0f : -1.25f);
        car.setSteeringAngleDeg(stopped ? 0.0f : 15.5f);
        using Gear = cereal::CarState::GearShifter;
        car.setGearShifter(stopped ? Gear::PARK : Gear::DRIVE);
        auto cruise = car.initCruiseState();
        cruise.setEnabled(!stopped);
        cruise.setSpeed(20.0f);
      } else if (i == 1) {
        event.initControlsState().setCurvature(stopped ? 0.0f : -0.125f);
      } else if (i == 2) {
        auto device = event.initDeviceState();
        device.setDeviceType(cereal::InitData::DeviceType::PC);
        device.setStarted(true);
        device.setFreeSpacePercent(37.5f);
        device.setMemoryUsagePercent(command == "live" ? 68 : 0);
        auto temperatures = device.initCpuTempC(2);
        temperatures.set(0, 46.0f);
        temperatures.set(1, 51.5f);
      } else if (i == 3) {
        auto camera = event.initRoadCameraState();
        camera.setFrameId(stopped ? 0 : exposure);
        camera.setTimestampSof(stamp - 20'000'000ULL);
        camera.setTimestampEof(stamp - 10'000'000ULL);
        camera.setSensor(cereal::FrameData::ImageSensor::OX03C10);
      } else if (i == 4) {
        auto calibration = event.initLiveCalibration();
        using Status = cereal::LiveCalibrationData::Status;
        calibration.setCalStatus(command == "uncalibrated" ? Status::UNCALIBRATED : Status::CALIBRATED);
        auto rpy = calibration.initRpyCalib(3);
        rpy.set(0, stopped ? 0.0f : 0.01f);
        rpy.set(1, stopped ? 0.0f : -0.02f);
        rpy.set(2, stopped ? 0.0f : 0.03f);
      } else if (i == 5) {
        event.initUiDebug().setRecording(!stopped);
      } else if (i == 6) {
        auto state = event.initSelfdriveState();
        using Alert = cereal::CarControl::HUDControl::AudibleAlert;
        state.setEnabled(!stopped);
        state.setAlertSound(stopped ? Alert::NONE : Alert::PROMPT);
      } else if (i == 7) {
        event.initCarrotMan().setLeftSec(stopped ? 0 : 4);
      } else if (i == 8) {
        auto model = event.initModelV2();
        model.setFrameId(stopped ? 0 : exposure);
        fill_line(model.initPosition(), 0.0f, 0.0f);
        auto lanes = model.initLaneLines(4);
        auto probabilities = model.initLaneLineProbs(4);
        for (int lane = 0; lane < 4; ++lane) {
          fill_line(lanes[lane], -5.4f + 3.6f * lane, 1.22f);
          probabilities.set(lane, 0.9f);
        }
        auto edges = model.initRoadEdges(2);
        auto deviations = model.initRoadEdgeStds(2);
        for (int edge = 0; edge < 2; ++edge) {
          fill_line(edges[edge], edge ? 6.0f : -6.0f, 1.22f);
          deviations.set(edge, 0.3f);
        }
      } else if (i == 9) {
        auto lead = event.initRadarState().initLeadOne();
        lead.setStatus(!stopped);
        lead.setRadar(true);
        lead.setRadarTrackId(7);
        lead.setDRel(32.0f);
        lead.setYRel(0.5f);
        lead.setVLeadK(12.0f);
      } else if (i == 10) {
        auto control = event.initCarControl();
        control.setLatActive(!stopped);
        control.setLongActive(!stopped);
      } else if (i == 11) {
        event.initLongitudinalPlan().setCruiseTarget(stopped ? 0.0f : 80.0f);
      } else {
        // The axes of the chip. The device leans a little forward.
        auto sensor = event.initAccelerometer();
        sensor.setTimestamp(stamp);
        auto force = sensor.initAcceleration().initV(3);
        force.set(0, 9.75f);
        force.set(1, 0.0f);
        force.set(2, stopped ? 0.0f : 0.5f);
      }
      auto bytes = message.toBytes();
      msgq_msg_t frame{command == "truncated" ? 7 : bytes.size(), reinterpret_cast<char *>(bytes.begin())};
      if (msgq_msg_send(&frame, &queues[i]) != static_cast<int>(frame.size)) return 2;
    }
    MessageBuilder message;
    auto event = message.initEvent();
    event.setLogMonoTime(stamp);
    event.setValid(command != "invalid");
    event.initManagerState();
    auto bytes = message.toBytes();
    msgq_msg_t frame{bytes.size(), reinterpret_cast<char *>(bytes.begin())};
    if (msgq_msg_send(&frame, &manager) != static_cast<int>(frame.size)) return 2;
    std::cout << stamp << std::endl;
  }
  for (auto &q : queues) msgq_close_queue(&q);
  msgq_close_queue(&manager);
  video.close();
  cabin.close();
}
