// H.264 decoding of the comma's navigation map video on a phone: the NDK
// MediaCodec decoder (the phone's hardware decoder) renders into an
// AImageReader, whose YUV_420_888 image is copied out as I420 planes.
// Synchronous: one call queues one access unit and takes the newest picture.
#include <android/log.h>
#include <media/NdkImage.h>
#include <media/NdkImageReader.h>
#include <media/NdkMediaCodec.h>
#include <media/NdkMediaFormat.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

typedef struct {
  AMediaCodec *codec;
  AImageReader *reader;
  int width, height;
  // Pictures released to the reader that have not been taken yet.
  int pending;
  // Access units queued and pictures copied out, for the log.
  long queued, pictures;
} carrot_h264;

static void report(char *error, size_t capacity, const char *what, int code) {
  if (error && capacity) snprintf(error, capacity, "%s (%d)", what, code);
}

void carrot_h264_free(carrot_h264 *decoder) {
  if (!decoder) return;
  if (decoder->codec) {
    AMediaCodec_stop(decoder->codec);
    AMediaCodec_delete(decoder->codec);
  }
  if (decoder->reader) AImageReader_delete(decoder->reader);
  free(decoder);
}

carrot_h264 *carrot_h264_new(int width, int height, char *error, size_t capacity) {
  if (width < 16 || height < 16 || width > 4096 || height > 4096) {
    report(error, capacity, "invalid H.264 size", width);
    return NULL;
  }
  carrot_h264 *decoder = calloc(1, sizeof(*decoder));
  if (!decoder) return NULL;
  decoder->width = width;
  decoder->height = height;
  media_status_t status = AImageReader_new(width, height, AIMAGE_FORMAT_YUV_420_888, 4, &decoder->reader);
  if (status != AMEDIA_OK) {
    report(error, capacity, "AImageReader_new failed", status);
    carrot_h264_free(decoder);
    return NULL;
  }
  ANativeWindow *window = NULL;
  status = AImageReader_getWindow(decoder->reader, &window);
  if (status != AMEDIA_OK || !window) {
    report(error, capacity, "AImageReader_getWindow failed", status);
    carrot_h264_free(decoder);
    return NULL;
  }
  decoder->codec = AMediaCodec_createDecoderByType("video/avc");
  if (!decoder->codec) {
    report(error, capacity, "no video/avc decoder", 0);
    carrot_h264_free(decoder);
    return NULL;
  }
  AMediaFormat *format = AMediaFormat_new();
  AMediaFormat_setString(format, AMEDIAFORMAT_KEY_MIME, "video/avc");
  AMediaFormat_setInt32(format, AMEDIAFORMAT_KEY_WIDTH, width);
  AMediaFormat_setInt32(format, AMEDIAFORMAT_KEY_HEIGHT, height);
  AMediaFormat_setInt32(format, AMEDIAFORMAT_KEY_MAX_INPUT_SIZE, width * height);
  // Picture out as soon as it is decoded. Without this the Qualcomm decoder
  // holds 12-21 pictures, and the map video comes in short bursts: a burst
  // shorter than that never shows. Unknown keys are ignored by other codecs.
  AMediaFormat_setInt32(format, "low-latency", 1);
  AMediaFormat_setInt32(format, "vendor.qti-ext-dec-low-latency.enable", 1);
  AMediaFormat_setInt32(format, "vendor.qti-ext-dec-picture-order.enable", 1);
  AMediaFormat_setInt32(format, "vendor.rtc-ext-dec-low-latency.enable", 1);
  AMediaFormat_setInt32(format, "priority", 0);
  status = AMediaCodec_configure(decoder->codec, format, window, NULL, 0);
  AMediaFormat_delete(format);
  if (status != AMEDIA_OK) {
    report(error, capacity, "AMediaCodec_configure failed", status);
    carrot_h264_free(decoder);
    return NULL;
  }
  status = AMediaCodec_start(decoder->codec);
  if (status != AMEDIA_OK) {
    report(error, capacity, "AMediaCodec_start failed", status);
    carrot_h264_free(decoder);
    return NULL;
  }
  char name[128] = "";
  char *codec_name = NULL;
  if (AMediaCodec_getName(decoder->codec, &codec_name) == AMEDIA_OK && codec_name) {
    snprintf(name, sizeof(name), "%s", codec_name);
    AMediaCodec_releaseName(decoder->codec, codec_name);
  }
  __android_log_print(ANDROID_LOG_INFO, "carrot_hud", "navi H.264 decoder %s %dx%d", name, width, height);
  return decoder;
}

static void copy_plane(uint8_t *out, int width, int height, const uint8_t *data, int length, int row_stride,
                       int pixel_stride, int left, int top) {
  for (int row = 0; row < height; row++) {
    long start = (long)(top + row) * row_stride + (long)left * pixel_stride;
    long end = start + (long)(width - 1) * pixel_stride;
    if (start < 0 || end >= length) {
      memset(out + (long)row * width, 128, (size_t)width);
      continue;
    }
    const uint8_t *source = data + start;
    uint8_t *target = out + (long)row * width;
    if (pixel_stride == 1) {
      memcpy(target, source, (size_t)width);
    } else {
      for (int column = 0; column < width; column++) target[column] = source[(long)column * pixel_stride];
    }
  }
}

// The newest picture into I420 planes of the configured size. 1: a picture,
// 0: none ready.
static int take(carrot_h264 *decoder, int wait_ms, uint8_t *y, uint8_t *u, uint8_t *v, uint64_t *sequence) {
  AImage *image = NULL;
  media_status_t status = AMEDIA_IMGREADER_NO_BUFFER_AVAILABLE;
  for (int waited = 0;; waited++) {
    status = AImageReader_acquireLatestImage(decoder->reader, &image);
    if (status == AMEDIA_OK || waited >= wait_ms) break;
    usleep(1000);
  }
  if (status != AMEDIA_OK || !image) return 0;
  decoder->pending = 0;
  decoder->pictures++;
  if (decoder->pictures == 1 || decoder->pictures % 1000 == 0) {
    __android_log_print(ANDROID_LOG_INFO, "carrot_hud", "navi H.264 picture %ld after %ld access units",
                        decoder->pictures, decoder->queued);
  }
  AImageCropRect crop = {0, 0, decoder->width, decoder->height};
  AImage_getCropRect(image, &crop);
  int width = crop.right - crop.left, height = crop.bottom - crop.top;
  if (width > decoder->width) width = decoder->width;
  if (height > decoder->height) height = decoder->height;
  int64_t stamp = 0;
  AImage_getTimestamp(image, &stamp);
  *sequence = (uint64_t)(stamp / 1000);
  int ok = width == decoder->width && height == decoder->height;
  for (int plane = 0; ok && plane < 3; plane++) {
    uint8_t *data = NULL;
    int length = 0, row_stride = 0, pixel_stride = 0;
    if (AImage_getPlaneData(image, plane, &data, &length) != AMEDIA_OK ||
        AImage_getPlaneRowStride(image, plane, &row_stride) != AMEDIA_OK ||
        AImage_getPlanePixelStride(image, plane, &pixel_stride) != AMEDIA_OK || !data) {
      ok = 0;
      break;
    }
    int shift = plane ? 1 : 0;
    copy_plane(plane == 0 ? y : plane == 1 ? u : v, width >> shift, height >> shift, data, length, row_stride,
               pixel_stride, crop.left >> shift, crop.top >> shift);
  }
  AImage_delete(image);
  return ok;
}

// Queues one access unit (`sequence` as its timestamp) and copies the newest
// decoded picture into `y`/`u`/`v` (width*height, then quarter size each).
// Returns 1 with a picture, 0 without one yet, -1 on a codec error.
int carrot_h264_decode(carrot_h264 *decoder, const uint8_t *data, size_t length, uint64_t sequence,
                       int timeout_ms, uint8_t *y, uint8_t *u, uint8_t *v, uint64_t *out_sequence,
                       char *error, size_t capacity) {
  int64_t wait_us = (int64_t)timeout_ms * 1000;
  ssize_t input = AMediaCodec_dequeueInputBuffer(decoder->codec, wait_us);
  if (input < 0) {
    report(error, capacity, "H.264 decoder input busy", (int)input);
    return -1;
  }
  size_t room = 0;
  uint8_t *buffer = AMediaCodec_getInputBuffer(decoder->codec, (size_t)input, &room);
  if (!buffer || length > room) {
    AMediaCodec_queueInputBuffer(decoder->codec, (size_t)input, 0, 0, (uint64_t)sequence, 0);
    report(error, capacity, "H.264 access unit exceeds input buffer", (int)length);
    return -1;
  }
  memcpy(buffer, data, length);
  media_status_t status =
      AMediaCodec_queueInputBuffer(decoder->codec, (size_t)input, 0, length, (uint64_t)sequence, 0);
  if (status != AMEDIA_OK) {
    report(error, capacity, "AMediaCodec_queueInputBuffer failed", status);
    return -1;
  }
  decoder->queued++;
  // Drain every finished picture to the reader; wait a little for this one.
  int64_t output_wait = wait_us < 30000 ? wait_us : 30000;
  for (int rounds = 0; rounds < 16; rounds++) {
    AMediaCodecBufferInfo info;
    ssize_t output = AMediaCodec_dequeueOutputBuffer(decoder->codec, &info, output_wait);
    if (output >= 0) {
      AMediaCodec_releaseOutputBuffer(decoder->codec, (size_t)output, info.size > 0);
      if (info.size > 0) decoder->pending++;
      output_wait = 0;
      continue;
    }
    if (output == AMEDIACODEC_INFO_OUTPUT_FORMAT_CHANGED || output == AMEDIACODEC_INFO_OUTPUT_BUFFERS_CHANGED) {
      continue;
    }
    break;
  }
  return take(decoder, decoder->pending ? 30 : 0, y, u, v, out_sequence);
}
