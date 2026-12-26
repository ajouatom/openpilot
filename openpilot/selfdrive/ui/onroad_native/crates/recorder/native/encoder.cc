#include "encoder.h"

#include <algorithm>
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <vector>

#include <fcntl.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

#include <linux/ion.h>
#include <linux/msm_ion.h>

#include "third_party/linux/include/msm_media_info.h"
// 이 차례여야 한다
#include "third_party/linux/include/v4l2-controls.h"
#include <linux/videodev2.h>

#define V4L2_QCOM_BUF_FLAG_CODECCONFIG 0x00020000
#define V4L2_QCOM_BUF_FLAG_EOS 0x02000000

// 설정과 순서는 주행 영상을 만드는 system/loggerd/encoder/v4l_encoder.cc 의 H.264 와 같다.
namespace {

constexpr const char *DEVICE = "/dev/v4l/by-path/platform-aa00000.qcom_vidc-video-index1";
constexpr v4l2_buf_type FRAMES = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
constexpr v4l2_buf_type PACKETS = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
constexpr uint32_t PACKET_BUFFERS = 6;

bool call(int fd, unsigned long request, void *argument, const char *what) {
  int result;
  do {
    result = ioctl(fd, request, argument);
  } while (result == -1 && errno == EINTR);
  if (result == -1 && what != nullptr) fprintf(stderr, "screen recorder: %s: %s\n", what, strerror(errno));
  return result != -1;
}

// 압축 칩과 CPU 가 함께 쓰는 메모리 (msgq/visionipc/visionbuf_ion.cc 와 같다)
struct IonBuffer {
  int ion = -1;
  int fd = -1;
  ion_user_handle_t handle = 0;
  void *data = MAP_FAILED;
  size_t len = 0;

  bool allocate(int ion_fd, size_t size) {
    ion = ion_fd;
    len = size;
    ion_allocation_data wanted = {};
    wanted.len = size;
    wanted.align = 4096;
    wanted.heap_id_mask = 1 << ION_IOMMU_HEAP_ID;
    wanted.flags = ION_FLAG_CACHED;
    if (!call(ion, ION_IOC_ALLOC, &wanted, "ION_IOC_ALLOC")) return false;
    handle = wanted.handle;
    ion_fd_data shared = {};
    shared.handle = handle;
    if (!call(ion, ION_IOC_SHARE, &shared, "ION_IOC_SHARE")) return false;
    fd = shared.fd;
    fcntl(fd, F_SETFD, FD_CLOEXEC);
    data = mmap(nullptr, size, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    if (data == MAP_FAILED) {
      perror("screen recorder: mmap");
      return false;
    }
    memset(data, 0, size);
    return true;
  }

  bool sync(unsigned int command) {
    ion_flush_data range = {};
    range.handle = handle;
    range.vaddr = data;
    range.length = len;
    ion_custom_data custom = {};
    custom.cmd = command;
    custom.arg = reinterpret_cast<unsigned long>(&range);
    return call(ion, ION_IOC_CUSTOM, &custom, "ION cache");
  }

  void free() {
    if (data != MAP_FAILED) munmap(data, len);
    if (fd >= 0) close(fd);
    if (handle != 0) {
      ion_handle_data old = {};
      old.handle = handle;
      call(ion, ION_IOC_FREE, &old, nullptr);
    }
  }
};

}  // namespace

struct RecorderEncoder {
  int fd = -1;
  int ion = -1;
  std::vector<IonBuffer> frames, packets;
  bool streaming = false;
  int lent = -1;  // 아직 돌려받지 못한 PACKETS 버퍼

  bool set(uint32_t id, int value, const char *what) {
    v4l2_control control = {};
    control.id = id;
    control.value = value;
    return call(fd, VIDIOC_S_CTRL, &control, what);
  }

  void try_set(uint32_t id, int value) {
    set(id, value, nullptr);
  }

  bool request(v4l2_buf_type type, uint32_t count) {
    v4l2_requestbuffers wanted = {};
    wanted.count = count;
    wanted.type = type;
    wanted.memory = V4L2_MEMORY_USERPTR;
    return call(fd, VIDIOC_REQBUFS, &wanted, count > 0 ? "VIDIOC_REQBUFS" : nullptr);
  }

  bool stream(v4l2_buf_type type, bool on) {
    return call(fd, on ? VIDIOC_STREAMON : VIDIOC_STREAMOFF, &type, on ? "VIDIOC_STREAMON" : nullptr);
  }

  bool queue(v4l2_buf_type type, uint32_t index, uint64_t at_us) {
    const IonBuffer &buffer = (type == FRAMES ? frames : packets)[index];
    return queue(type, index, buffer.fd, buffer.data, buffer.len, at_us);
  }

  bool queue(v4l2_buf_type type, uint32_t index, int memory, const void *data, size_t len, uint64_t at_us) {
    v4l2_plane plane = {};
    plane.bytesused = len;
    plane.length = len;
    plane.m.userptr = reinterpret_cast<unsigned long>(data);
    plane.reserved[0] = static_cast<unsigned int>(memory);
    v4l2_buffer wanted = {};
    wanted.index = index;
    wanted.type = type;
    wanted.flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
    wanted.timestamp.tv_sec = at_us / 1000000;
    wanted.timestamp.tv_usec = at_us % 1000000;
    wanted.memory = V4L2_MEMORY_USERPTR;
    wanted.m.planes = &plane;
    wanted.length = 1;
    return call(fd, VIDIOC_QBUF, &wanted, "VIDIOC_QBUF");
  }

  // 1 꺼냄, 0 없음, -1 오류
  int dequeue(v4l2_buf_type type, v4l2_buffer *out, v4l2_plane *plane) {
    *plane = {};
    *out = {};
    out->type = type;
    out->memory = V4L2_MEMORY_USERPTR;
    out->m.planes = plane;
    out->length = 1;
    if (call(fd, VIDIOC_DQBUF, out, nullptr)) return 1;
    if (errno == EAGAIN) return 0;
    perror("screen recorder: VIDIOC_DQBUF");
    return -1;
  }

  // 넣는 크기와 나오는 크기가 다르면 칩이 줄인다.
  bool formats(uint32_t width, uint32_t height, uint32_t out_width, uint32_t out_height, uint32_t fps, size_t *frame_len, size_t *packet_len) {
    v4l2_format packet = {};
    packet.type = PACKETS;
    packet.fmt.pix_mp.width = out_width;
    packet.fmt.pix_mp.height = out_height;
    packet.fmt.pix_mp.pixelformat = V4L2_PIX_FMT_H264;
    packet.fmt.pix_mp.field = V4L2_FIELD_ANY;
    packet.fmt.pix_mp.colorspace = V4L2_COLORSPACE_DEFAULT;
    if (!call(fd, VIDIOC_S_FMT, &packet, "VIDIOC_S_FMT H264")) return false;

    v4l2_streamparm rate = {};
    rate.type = FRAMES;
    rate.parm.output.timeperframe.numerator = 1;
    rate.parm.output.timeperframe.denominator = fps;
    if (!call(fd, VIDIOC_S_PARM, &rate, "VIDIOC_S_PARM")) return false;

    v4l2_format frame = {};
    frame.type = FRAMES;
    frame.fmt.pix_mp.width = width;
    frame.fmt.pix_mp.height = height;
    frame.fmt.pix_mp.pixelformat = V4L2_PIX_FMT_NV12;
    frame.fmt.pix_mp.field = V4L2_FIELD_ANY;
    frame.fmt.pix_mp.colorspace = V4L2_COLORSPACE_470_SYSTEM_BG;
    if (!call(fd, VIDIOC_S_FMT, &frame, "VIDIOC_S_FMT NV12")) return false;

    bool kept = packet.fmt.pix_mp.width == out_width && packet.fmt.pix_mp.height == out_height &&
                frame.fmt.pix_mp.width == width && frame.fmt.pix_mp.height == height &&
                packet.fmt.pix_mp.plane_fmt[0].sizeimage > 0;
    if (!kept) {
      fprintf(stderr, "screen recorder: the encoder refused %ux%u\n", width, height);
      return false;
    }
    *packet_len = packet.fmt.pix_mp.plane_fmt[0].sizeimage;
    *frame_len = std::max<size_t>(frame.fmt.pix_mp.plane_fmt[0].sizeimage, VENUS_BUFFER_SIZE(COLOR_FMT_NV12, width, height));
    return true;
  }

  bool controls(uint32_t key_every, uint32_t bitrate) {
    return set(V4L2_CID_MPEG_VIDEO_BITRATE, bitrate, "bitrate") &&
           set(V4L2_CID_MPEG_VIDC_VIDEO_NUM_P_FRAMES, key_every - 1, "P frames") &&
           set(V4L2_CID_MPEG_VIDC_VIDEO_NUM_B_FRAMES, 0, "B frames") &&
           set(V4L2_CID_MPEG_VIDEO_HEADER_MODE, V4L2_MPEG_VIDEO_HEADER_MODE_SEPARATE, "header mode") &&
           set(V4L2_CID_MPEG_VIDC_VIDEO_RATE_CONTROL, V4L2_CID_MPEG_VIDC_VIDEO_RATE_CONTROL_VBR_CFR, "rate control") &&
           // 주행 영상을 밀어내지 않는다
           set(V4L2_CID_MPEG_VIDC_VIDEO_PRIORITY, V4L2_MPEG_VIDC_VIDEO_PRIORITY_REALTIME_DISABLE, "priority") &&
           set(V4L2_CID_MPEG_VIDC_VIDEO_IDR_PERIOD, 1, "IDR period") &&
           set(V4L2_CID_MPEG_VIDEO_H264_PROFILE, V4L2_MPEG_VIDEO_H264_PROFILE_HIGH, "profile") &&
           set(V4L2_CID_MPEG_VIDEO_H264_LEVEL, V4L2_MPEG_VIDEO_H264_LEVEL_UNKNOWN, "level") &&
           set(V4L2_CID_MPEG_VIDEO_H264_ENTROPY_MODE, V4L2_MPEG_VIDEO_H264_ENTROPY_MODE_CABAC, "entropy mode") &&
           set(V4L2_CID_MPEG_VIDC_VIDEO_H264_CABAC_MODEL, V4L2_CID_MPEG_VIDC_VIDEO_H264_CABAC_MODEL_0, "CABAC model") &&
           set(V4L2_CID_MPEG_VIDEO_H264_LOOP_FILTER_MODE, 0, "loop filter") &&
           set(V4L2_CID_MPEG_VIDEO_H264_LOOP_FILTER_ALPHA, 0, "loop filter alpha") &&
           set(V4L2_CID_MPEG_VIDEO_H264_LOOP_FILTER_BETA, 0, "loop filter beta") &&
           set(V4L2_CID_MPEG_VIDEO_MULTI_SLICE_MODE, 0, "slices");
  }

  bool open_devices() {
    fd = ::open(DEVICE, O_RDWR | O_NONBLOCK | O_CLOEXEC);
    ion = ::open("/dev/ion", O_RDWR | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0 || ion < 0) {
      perror("screen recorder: open");
      return false;
    }
    return true;
  }

  // 나올 자리를 채우고 돌리기 시작한다.
  bool start(size_t packet_len) {
    packets.resize(PACKET_BUFFERS);
    for (IonBuffer &buffer : packets) {
      if (!buffer.allocate(ion, packet_len)) return false;
    }
    streaming = true;
    if (!stream(PACKETS, true) || !stream(FRAMES, true)) return false;
    for (uint32_t i = 0; i < PACKET_BUFFERS; ++i) {
      if (!queue(PACKETS, i, 0)) return false;
    }
    return true;
  }

  bool open_live(const RecorderLive &plan, uint32_t inputs) {
    if (plan.stride != VENUS_Y_STRIDE(COLOR_FMT_NV12, plan.width) ||
        plan.uv_offset != plan.stride * VENUS_Y_SCANLINES(COLOR_FMT_NV12, plan.height)) {
      fprintf(stderr, "screen recorder: the encoder cannot read %ux%u with stride %u\n", plan.width, plan.height, plan.stride);
      return false;
    }
    size_t frame_len = 0, packet_len = 0;
    if (!open_devices() ||
        !formats(plan.width, plan.height, plan.out_width, plan.out_height, plan.fps, &frame_len, &packet_len) ||
        !controls(plan.key_every, plan.bitrate)) {
      return false;
    }
    // 아래 둘은 되면 좋은 것이다. 좁은 길에서도 장마다 크기가 고르고, 푸는 쪽이 뒤 장을 기다리지 않는다.
    try_set(V4L2_CID_MPEG_VIDC_VIDEO_RATE_CONTROL, V4L2_CID_MPEG_VIDC_VIDEO_RATE_CONTROL_CBR_CFR);
    try_set(V4L2_CID_MPEG_VIDC_VIDEO_H264_VUI_BITSTREAM_RESTRICT, V4L2_MPEG_VIDC_VIDEO_H264_VUI_BITSTREAM_RESTRICT_ENABLED);
    return request(PACKETS, PACKET_BUFFERS) && request(FRAMES, inputs) && start(packet_len);
  }

  bool open(uint32_t width, uint32_t height, uint32_t fps, uint32_t bitrate, uint32_t inputs, RecorderLayout *layout) {
    if (!open_devices()) return false;
    size_t frame_len = 0, packet_len = 0;
    // 1초마다 혼자 풀리는 장. 파일을 그 앞에서 나누고, 갑자기 꺼져도 그만큼만 잃는다
    if (!formats(width, height, width, height, fps, &frame_len, &packet_len) || !controls(fps, bitrate)) return false;
    if (!request(PACKETS, PACKET_BUFFERS) || !request(FRAMES, inputs)) return false;
    frames.resize(inputs);
    for (IonBuffer &buffer : frames) {
      if (!buffer.allocate(ion, frame_len)) return false;
    }
    if (!start(packet_len)) return false;
    const uint32_t stride = VENUS_Y_STRIDE(COLOR_FMT_NV12, width);
    *layout = {
      .width = width,
      .height = height,
      .stride = stride,
      .uv_offset = stride * VENUS_Y_SCANLINES(COLOR_FMT_NV12, height),
      .len = static_cast<uint32_t>(frame_len),
    };
    return true;
  }

  int next(RecorderEvent *event) {
    if (lent >= 0) {
      const uint32_t index = lent;
      lent = -1;
      if (!queue(PACKETS, index, 0)) return -1;
    }
    v4l2_buffer buffer;
    v4l2_plane plane;
    *event = {};
    int result = dequeue(FRAMES, &buffer, &plane);
    if (result != 0) {
      event->kind = RECORDER_FREED;
      event->index = buffer.index;
      return result;
    }
    result = dequeue(PACKETS, &buffer, &plane);
    if (result <= 0) return result;
    lent = buffer.index;
    IonBuffer &packet = packets[buffer.index];
    if (plane.bytesused > 0 && !packet.sync(ION_IOC_INV_CACHES)) return -1;
    event->index = buffer.index;
    event->data = static_cast<const uint8_t *>(packet.data) + plane.data_offset;
    event->size = plane.bytesused;
    event->at_us = static_cast<uint64_t>(buffer.timestamp.tv_sec) * 1000000 + buffer.timestamp.tv_usec;
    event->kind = (buffer.flags & V4L2_QCOM_BUF_FLAG_EOS)           ? RECORDER_END
                  : (buffer.flags & V4L2_QCOM_BUF_FLAG_CODECCONFIG) ? RECORDER_CONFIG
                                                                    : RECORDER_UNIT;
    return 1;
  }

  ~RecorderEncoder() {
    if (streaming) {
      stream(FRAMES, false);
      stream(PACKETS, false);
    }
    if (fd >= 0) {
      request(FRAMES, 0);
      request(PACKETS, 0);
      ::close(fd);
    }
    for (IonBuffer &buffer : frames) buffer.free();
    for (IonBuffer &buffer : packets) buffer.free();
    if (ion >= 0) ::close(ion);
  }
};

RecorderEncoder *recorder_encoder_open(uint32_t width, uint32_t height, uint32_t fps, uint32_t bitrate, uint32_t inputs, RecorderLayout *layout) {
  auto *encoder = new RecorderEncoder;
  if (encoder->open(width, height, fps, bitrate, inputs, layout)) return encoder;
  delete encoder;
  return nullptr;
}

int recorder_encoder_fd(const RecorderEncoder *encoder) {
  return encoder->fd;
}

int recorder_encoder_input(const RecorderEncoder *encoder, uint32_t index) {
  return encoder->frames[index].fd;
}

bool recorder_encoder_submit(RecorderEncoder *encoder, uint32_t index, uint64_t at_us) {
  // 그림은 다른 프로세스가 CPU 로 적었다. 칩이 읽기 전에 캐시를 메모리로 내린다.
  return encoder->frames[index].sync(ION_IOC_CLEAN_CACHES) && encoder->queue(FRAMES, index, at_us);
}

int recorder_encoder_next(RecorderEncoder *encoder, RecorderEvent *event) {
  return encoder->next(event);
}

bool recorder_encoder_finish(RecorderEncoder *encoder) {
  v4l2_encoder_cmd command = {};
  command.cmd = V4L2_ENC_CMD_STOP;
  return call(encoder->fd, VIDIOC_ENCODER_CMD, &command, "VIDIOC_ENCODER_CMD");
}

void recorder_encoder_close(RecorderEncoder *encoder) {
  delete encoder;
}

RecorderEncoder *recorder_live_open(const RecorderLive *plan, uint32_t inputs) {
  auto *encoder = new RecorderEncoder;
  if (encoder->open_live(*plan, inputs)) return encoder;
  delete encoder;
  return nullptr;
}

bool recorder_live_submit(RecorderEncoder *encoder, uint32_t index, int fd, const uint8_t *data, size_t len, uint64_t at_us) {
  // camerad 의 영상은 CPU 를 거치지 않아 캐시를 내릴 것이 없다. v4l_encoder.cc 와 같다.
  return encoder->queue(FRAMES, index, fd, data, len, at_us);
}

bool recorder_live_key_frame(RecorderEncoder *encoder) {
  return encoder->set(V4L2_CID_MPEG_VIDC_VIDEO_REQUEST_IFRAME, 1, "key frame");
}

bool recorder_live_set_bitrate(RecorderEncoder *encoder, uint32_t bitrate) {
  return encoder->set(V4L2_CID_MPEG_VIDEO_BITRATE, bitrate, "bitrate");
}
