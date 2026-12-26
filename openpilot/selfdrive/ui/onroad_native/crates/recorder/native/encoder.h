// 기기의 영상 압축 칩(msm_vidc)을 여닫는 얇은 C 함수들. 실패하면 까닭을 stderr 에 적고 오류를 돌려준다.
#pragma once

#include <cstddef>
#include <cstdint>

extern "C" {

struct RecorderEncoder;

struct RecorderLayout {
  uint32_t width;
  uint32_t height;
  uint32_t stride;
  uint32_t uv_offset;
  uint32_t len;
};

enum RecorderEventKind : uint32_t {
  RECORDER_FREED = 1,   // index 번째 입력을 다시 쓸 수 있다
  RECORDER_CONFIG = 2,  // SPS 와 PPS
  RECORDER_UNIT = 3,    // 압축한 한 장
  RECORDER_END = 4,     // finish 뒤의 마지막
};

struct RecorderEvent {
  uint32_t kind;
  uint32_t index;
  const uint8_t *data;  // 다음 recorder_encoder_next 까지만 쓴다
  size_t size;
  uint64_t at_us;
};

// 실패하면 NULL
RecorderEncoder *recorder_encoder_open(uint32_t width, uint32_t height, uint32_t fps, uint32_t bitrate, uint32_t inputs, RecorderLayout *layout);
// 일이 생기면 POLLIN 이나 POLLOUT 이 온다
int recorder_encoder_fd(const RecorderEncoder *encoder);
// 입력 버퍼의 dmabuf. 빌려줄 뿐이다
int recorder_encoder_input(const RecorderEncoder *encoder, uint32_t index);
bool recorder_encoder_submit(RecorderEncoder *encoder, uint32_t index, uint64_t at_us);
// 1 일이 있음, 0 없음, -1 오류. 기다리지 않는다
int recorder_encoder_next(RecorderEncoder *encoder, RecorderEvent *event);
// 더 넣을 것이 없다. 남은 장이 다 나온 뒤 RECORDER_END 가 온다
bool recorder_encoder_finish(RecorderEncoder *encoder);
void recorder_encoder_close(RecorderEncoder *encoder);

// 카메라의 버퍼를 옮기지 않고 그대로 넣는 압축기. 그림이 나온 곳의 배치와 내보낼 크기가 다를 수 있다.
struct RecorderLive {
  uint32_t width;
  uint32_t height;
  uint32_t stride;
  uint32_t uv_offset;
  uint32_t out_width;
  uint32_t out_height;
  uint32_t fps;
  uint32_t bitrate;
  uint32_t key_every;  // 이만큼마다 혼자 풀리는 장
};

// 실패하면 NULL. fd · next · close 는 위의 것을 함께 쓴다. input 과 submit 은 쓰지 않는다. inputs 는 넣을 자리의 수다.
RecorderEncoder *recorder_live_open(const RecorderLive *plan, uint32_t inputs);
// RECORDER_FREED 가 올 때까지 칩이 이 메모리를 읽는다
bool recorder_live_submit(RecorderEncoder *encoder, uint32_t index, int fd, const uint8_t *data, size_t len, uint64_t at_us);
// 다음에 넣는 장을 혼자 풀리게 한다
bool recorder_live_key_frame(RecorderEncoder *encoder);
bool recorder_live_set_bitrate(RecorderEncoder *encoder, uint32_t bitrate);

}
