// 온로드 네이티브 C API. 문자열은 UTF-8, 반환값 0 은 성공, 음수는 오류.
// 모두 파이썬 메인 스레드에서 부른다. stop 만 다른 스레드에서 올 수 있다. Rust 패닉은 밖으로 나오지 않고 오류가 된다.
#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define CARROT_ONROAD_ABI 3

uint32_t carrot_onroad_abi_version(void);

typedef struct {
  uint32_t size;     // sizeof(carrot_onroad_config)
  uint32_t device;   // 0 자동, 1 C3, 2 C4
  uint32_t present;  // 0 자동, 1 평면, 2 합성
  uint32_t raster;   // 0 자동, 1 GLES, 2 CPU
  uint32_t follow;   // 한 장을 그릴 때. 0 자동(주행 모델), 1 카메라 장면마다, 2 주행 모델마다
  const char *assets_dir;
  const char *locale;
} carrot_onroad_config;

// 화면·GPU·메시지 구독은 아직 건드리지 않는다. 실패하면 기존 UI 가 그대로 시작한다. 길어도 3초쯤 뒤에는 돌아온다.
int32_t carrot_onroad_create(const carrot_onroad_config *config, void **handle);

// 화면을 넘겨받아 그리기 시작한다. yield_display 뒤에 다시 부를 수 있다. 그 전에 쌓인 터치 이벤트는 버린다.
// drm_fd 는 빌려줄 뿐이며 닫지 않는다. raylib 이 같은 fd 를 쓰고 있다. PC 에서는 -1.
int32_t carrot_onroad_start(void *handle, int32_t drm_fd);

enum {
  CARROT_ONROAD_EVENT_SETTINGS = 1,      // 설정 열기. value 0 장치, 1 토글(마이크 표시를 눌렀을 때)
  CARROT_ONROAD_EVENT_CARROT_WEB = 2,    // Carrot Web 열기
  CARROT_ONROAD_EVENT_FAILED = 3,        // 더 그릴 수 없음. value 는 오류 번호
  CARROT_ONROAD_EVENT_TOUCHED = 4,       // 네이티브의 버튼·밀기·충격 안내가 쓰지 않은 탭이 끝남. C4 는 홈으로 간다
  CARROT_ONROAD_EVENT_EXPERIMENTAL = 5,  // 실험 모드 바꾸기. 허용 조건은 Python 이 확인한다
  CARROT_ONROAD_EVENT_BOOKMARK = 6,      // 북마크. 기존 UI 가 밀기를 꺼 두어 지금은 보내지 않는다
};

typedef struct {
  uint32_t kind;
  int32_t value;
} carrot_onroad_event;

// 1 이벤트 있음, 0 시간 지남, 음수 오류. 그리는 동안 3초쯤 새 화면이 나가지 않으면 FAILED 를 준다. 그래서 그리는
// 동안에는 계속 불러야 한다.
int32_t carrot_onroad_wait_event(void *handle, uint32_t timeout_ms, carrot_onroad_event *out);

// 화면을 돌려준다. 0 을 돌려준 뒤에는 커밋하지 않는다. 돌려주기 전에 자기가 켠 평면을 끄고, start 때 CRTC 에
// 걸려 있던 raylib 의 버퍼와 기본 평면 상태를 되돌려야 한다. raylib 은 모드를 다시 잡지 않고 페이지만 넘긴다.
int32_t carrot_onroad_yield_display(void *handle, uint32_t timeout_ms);

typedef struct {
  uint32_t size;  // sizeof(carrot_onroad_stats_t)
  uint64_t frames;
  uint64_t dropped;
  float draw_ms_avg;
  float draw_ms_max;
  int32_t last_error;
  uint64_t uneven;     // 화면에 50ms 머물지 못한 장면의 수
  float delay_ms_avg;  // 장면을 찍기 시작해서 화면에 걸기까지. 보이는 것은 그다음 vblank 다
} carrot_onroad_stats_t;

int32_t carrot_onroad_stats(void *handle, carrot_onroad_stats_t *out);

// 화면에 나간 그림을 이 소켓(유닉스 SEQPACKET)으로 이어진 녹화 프로세스에 넘긴다. -1 은 끝. 소켓은 복제해서 쓰므로 부른
// 쪽이 닫는다. 화면을 돌려주거나 녹화에 문제가 생기면 저절로 끝나고 소켓이 닫힌다. 화면은 그대로 그린다.
int32_t carrot_onroad_record(void *handle, int32_t socket);

// 녹화 프로세스가 부른다. handle 이 필요 없다. 소켓이 닫힐 때까지 folder 에 1분짜리 mp4 를 적고 돌아온다. device 는 1 C3, 2 C4.
int32_t carrot_onroad_recorder(int32_t socket, uint32_t device, const char *folder);

// 화면을 쥐고 있으면 돌려주고, 멈추고, 해제한다. handle 은 더 쓰지 않는다. 그리는 스레드가 멈춰 있으면 돌아오지 않는다.
void carrot_onroad_stop(void *handle);

#ifdef __cplusplus
}
#endif
