// Rust 가 부르는 얇은 C 함수들. 예외는 밖으로 나가지 않는다.
#pragma once

#include <cstddef>
#include <cstdint>

extern "C" {

struct IngestBus;
struct IngestCamera;

struct IngestCameraFrame {
  const uint8_t *data;
  size_t len;
  size_t width;
  size_t height;
  size_t stride;
  size_t uv_offset;
  size_t index;
  uint64_t timestamp_sof;
  uint64_t timestamp_eof;
  uint32_t frame_id;
  int32_t fd;
};

struct IngestNow {
  double monotonic_s;
  uint8_t hour, minute, month, day, weekday;
};

// 실패하면 NULL 이고 까닭은 errno 에 남는다.
IngestBus *ingest_bus_open(const char *const *names, const size_t *sizes, size_t count);
void ingest_bus_close(IngestBus *bus);
// 닫기 바로 앞에 부른다. 그 뒤에 온 구독이 없으면 자리를 돌려준다.
void ingest_bus_leave(IngestBus *bus);
// index 번째 구독에 새 메시지가 올 때까지 기다린다. 왔으면 true. 마지막에 기다린 구독만 스레드를 깨운다.
bool ingest_bus_wait(IngestBus *bus, size_t index, int timeout_ms);
// 가장 새 메시지. 새것이 없으면 NULL. 다음 호출 전까지만 쓸 수 있다.
const uint8_t *ingest_bus_receive(IngestBus *bus, size_t index, size_t *size);

IngestCamera *ingest_camera_open(int stream);
void ingest_camera_close(IngestCamera *camera);
bool ingest_camera_connected(const IngestCamera *camera);
// 기다리지 않고 한 번만 시도한다. 전에 받은 버퍼는 모두 무효가 된다.
bool ingest_camera_connect(IngestCamera *camera);
bool ingest_camera_receive(IngestCamera *camera, int timeout_ms, IngestCameraFrame *out);

IngestNow ingest_now();

// 부른 스레드만 막는다.
void ingest_block_stop_signals();

}
