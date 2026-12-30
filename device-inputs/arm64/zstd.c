// Local ARM64 decompression companion for device_build.sh.
// Supports only its "cat ... | zstd -dc -T0 | tar ..." invocation.
#include <errno.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include <zstd.h>

static unsigned char input[128 * 1024];
static unsigned char output[128 * 1024];

static int emit(size_t bytes) {
  for (size_t pos = 0; pos < bytes; ) {
    ssize_t n = write(STDOUT_FILENO, output + pos, bytes - pos);
    if (n < 0 && errno == EINTR) continue;
    if (n <= 0) {
      if (n == 0) errno = EIO;
      perror("zstd: write");
      return 1;
    }
    pos += (size_t)n;
  }
  return 0;
}

static int decode(ZSTD_DStream *ctx) {
  size_t hint = ZSTD_initDStream(ctx);
  // Bound the history buffer like the stock CLI. Asset windows are 2-8 MiB.
  if (!ZSTD_isError(hint)) hint = ZSTD_DCtx_setParameter(ctx, ZSTD_d_windowLogMax, 27);
  if (ZSTD_isError(hint)) {
    fprintf(stderr, "zstd: %s\n", ZSTD_getErrorName(hint));
    return 1;
  }
  hint = 1;  // Reject empty input as well as incomplete final frames.
  for (;;) {
    ssize_t n = read(STDIN_FILENO, input, sizeof input);
    if (n < 0 && errno == EINTR) continue;
    if (n < 0) {
      perror("zstd: read");
      return 1;
    }
    if (n == 0) {
      if (!hint) return 0;
      fputs("zstd: missing or truncated input\n", stderr);
      return 1;
    }
    ZSTD_inBuffer in = {input, (size_t)n, 0};
    ZSTD_outBuffer out;
    do {
      out = (ZSTD_outBuffer){output, sizeof output, 0};
      hint = ZSTD_decompressStream(ctx, &out, &in);
      if (ZSTD_isError(hint)) {
        fprintf(stderr, "zstd: %s\n", ZSTD_getErrorName(hint));
        return 1;
      }
      if (emit(out.pos)) return 1;
    } while (in.pos < in.size || (hint && out.pos == out.size));
  }
}

int main(int argc, char **argv) {
  if (argc != 3 || strcmp(argv[1], "-dc") || strcmp(argv[2], "-T0")) {
    fputs("usage: zstd -dc -T0 < in.zst > out\n", stderr);
    return 2;
  }
  ZSTD_DStream *ctx = ZSTD_createDStream();
  if (!ctx) {
    fputs("zstd: memory allocation failed\n", stderr);
    return 1;
  }
  int status = decode(ctx);
  ZSTD_freeDStream(ctx);
  return status;
}
