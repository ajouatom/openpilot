// 시험에서 openpilot 대신 보내는 쪽. 본 프로그램은 부르지 않아 링크할 때 빠진다.
#include "shim.h"

#include <cstring>

#include "msgq/msgq.h"
#include "msgq/visionipc/visionipc_server.h"

extern "C" {

msgq_queue_t *ingest_fake_publisher(const char *name, size_t size) {
  auto *queue = new msgq_queue_t();
  if (msgq_new_queue(queue, name, size) != 0) return nullptr;
  msgq_init_publisher(queue);
  return queue;
}

bool ingest_fake_publish(msgq_queue_t *queue, const uint8_t *data, size_t size) {
  msgq_msg_t message = {size, const_cast<char *>(reinterpret_cast<const char *>(data))};
  return msgq_msg_send(&message, queue) == static_cast<int>(size);
}

VisionIpcServer *ingest_fake_camera(int stream, size_t width, size_t height, size_t stride) {
  auto *server = new VisionIpcServer("camerad");
  const size_t uv_offset = stride * height;
  server->create_buffers_with_sizes(static_cast<VisionStreamType>(stream), 4, width, height,
                                    uv_offset * 3 / 2, stride, uv_offset);
  server->start_listener();
  return server;
}

void ingest_fake_camera_send(VisionIpcServer *server, int stream, uint32_t frame_id, uint8_t shade) {
  VisionBuf *buffer = server->get_buffer(static_cast<VisionStreamType>(stream));
  memset(buffer->addr, shade, buffer->len);
  VisionIpcBufExtra extra = {frame_id, frame_id * 10ULL, frame_id * 10ULL + 5, true};
  server->send(buffer, &extra);
}

void ingest_fake_camera_stop(VisionIpcServer *server) {
  delete server;
}

}
