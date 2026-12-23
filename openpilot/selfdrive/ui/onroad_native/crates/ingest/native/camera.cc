#include "shim.h"

#include <cerrno>
#include <csignal>
#include <pthread.h>

#include "msgq/visionipc/visionipc_client.h"

struct IngestCamera {
  VisionIpcClient client;
  explicit IngestCamera(int stream) : client("camerad", static_cast<VisionStreamType>(stream), true) {}
};

namespace {

// msgq 는 새 메시지를 SIGUSR2 로 알린다. 연결 소켓을 읽다가 끊기면
// VisionIpcClient 가 assert 로 죽으므로 그동안만 막아 둔다.
class SignalBlock {
public:
  SignalBlock() {
    sigset_t wakeup;
    sigemptyset(&wakeup);
    sigaddset(&wakeup, SIGUSR2);
    pthread_sigmask(SIG_BLOCK, &wakeup, &previous_);
  }
  ~SignalBlock() { pthread_sigmask(SIG_SETMASK, &previous_, nullptr); }

private:
  sigset_t previous_;
};

}  // namespace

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
  SignalBlock block;
  camera->client.connect(false);
  return ingest_camera_connected(camera);
}

bool ingest_camera_receive(IngestCamera *camera, int timeout_ms, IngestCameraFrame *out) {
  VisionIpcBufExtra extra = {};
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
