#include "shim.h"

#include <optional>

#include "msgq/visionipc/visionipc_client.h"
#include "wakeup.h"

struct IngestCamera {
  VisionIpcClient client;
  explicit IngestCamera(int stream) : client("camerad", static_cast<VisionStreamType>(stream), true) {}
};

IngestCamera *ingest_camera_open(int stream) {
  return new IngestCamera(stream);
}

void ingest_camera_close(IngestCamera *camera) {
  delete camera;
}

bool ingest_camera_connected(const IngestCamera *camera) {
  // camerad 가 이 카메라를 아직 만들지 않았으면 버퍼 없이 연결된다.
  return camera->client.connected && camera->client.num_buffers > 0;
}

bool ingest_camera_connect(IngestCamera *camera) {
  // 연결 소켓을 읽다가 신호에 끊기면 VisionIpcClient 가 assert 로 죽는다.
  const WakeupMask closed(SIG_BLOCK);
  camera->client.connect(false);
  return ingest_camera_connected(camera);
}

bool ingest_camera_receive(IngestCamera *camera, int timeout_ms, IngestCameraFrame *out) {
  VisionIpcBufExtra extra = {};
  // msgq 는 잠든 채 신호로 깨기를 기다린다. 구독이 신호를 막아 둔 스레드라 기다릴 때만 연다.
  std::optional<WakeupMask> open;
  if (timeout_ms > 0) open.emplace(SIG_UNBLOCK);
  const VisionBuf *buffer = camera->client.recv(&extra, timeout_ms);
  if (buffer == nullptr) return false;
  *out = {
    .data = buffer->y,
    .len = buffer->len,
    .width = buffer->width,
    .height = buffer->height,
    .stride = buffer->stride,
    .uv_offset = buffer->uv_offset,
    .index = buffer->idx,
    .timestamp_sof = extra.timestamp_sof,
    .timestamp_eof = extra.timestamp_eof,
    .frame_id = extra.frame_id,
    .fd = buffer->fd,
  };
  return true;
}
