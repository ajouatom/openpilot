// JNI argument handling for io.zoompilot.jetlink.hud.ClusterNative. The
// exported Java_* symbols are Rust wrappers (src/jni.rs): a cdylib exports
// only Rust symbols, and referencing these helpers keeps them linked.
#include <android/log.h>
#include <jni.h>
#include <pthread.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

void *carrot_hud_new(const char *root, const char *params_dir, int width, int height);
int carrot_hud_feed(void *handle, const uint8_t *data, size_t len);
int carrot_hud_navi(void *handle, const uint8_t *data, size_t len);
int carrot_hud_set_screen_mode(void *handle, int mode);
int carrot_hud_render(void *handle, int utc_offset_seconds, uint8_t *out, size_t capacity);
const char *carrot_hud_error(void);
void carrot_hud_free(void *handle);

#define FN(name) carrot_jni_##name

// The renderer's messages (raylib through the startup UI's logging, Rust
// panics and eprintln) go to stderr, which an Android app discards: copy it,
// line by line, into logcat under "carrot_hud", where the app's log upload
// (logcat --pid) picks it up.
static void *stderr_pump(void *arg) {
  int fd = (int)(intptr_t)arg;
  char buffer[1024];
  size_t used = 0;
  for (;;) {
    ssize_t got = read(fd, buffer + used, sizeof(buffer) - 1 - used);
    if (got <= 0) break;
    used += (size_t)got;
    size_t start = 0;
    for (size_t i = 0; i < used; i++) {
      if (buffer[i] == '\n') {
        buffer[i] = 0;
        if (i > start) __android_log_write(ANDROID_LOG_WARN, "carrot_hud", buffer + start);
        start = i + 1;
      }
    }
    if (start == 0 && used == sizeof(buffer) - 1) {
      buffer[used] = 0;
      __android_log_write(ANDROID_LOG_WARN, "carrot_hud", buffer);
      used = 0;
    } else if (start > 0) {
      memmove(buffer, buffer + start, used - start);
      used -= start;
    }
  }
  close(fd);
  return NULL;
}

static void stderr_to_logcat(void) {
  int pipes[2];
  pthread_t thread;
  if (pipe(pipes) != 0) {
    __android_log_write(ANDROID_LOG_WARN, "carrot_hud", "stderr to logcat: no pipe");
    return;
  }
  setvbuf(stderr, NULL, _IOLBF, 0);
  if (dup2(pipes[1], STDERR_FILENO) < 0 ||
      pthread_create(&thread, NULL, stderr_pump, (void *)(intptr_t)pipes[0]) != 0) {
    __android_log_write(ANDROID_LOG_WARN, "carrot_hud", "stderr to logcat: not started");
    close(pipes[0]);
    close(pipes[1]);
    return;
  }
  pthread_detach(thread);
  close(pipes[1]);
  __android_log_write(ANDROID_LOG_INFO, "carrot_hud", "renderer messages: stderr to logcat");
}

static pthread_once_t stderr_once = PTHREAD_ONCE_INIT;

jlong FN(nativeCreate)(JNIEnv *env, jclass cls, jstring root, jstring params,
                                         jint width, jint height) {
  (void)cls;
  pthread_once(&stderr_once, stderr_to_logcat);
  const char *r = (*env)->GetStringUTFChars(env, root, NULL);
  const char *p = (*env)->GetStringUTFChars(env, params, NULL);
  __android_log_print(ANDROID_LOG_INFO, "carrot_hud", "renderer opening %dx%d root=%s params=%s", width, height,
                      r ? r : "?", p ? p : "?");
  void *handle = (r && p) ? carrot_hud_new(r, p, width, height) : NULL;
  if (handle) {
    __android_log_write(ANDROID_LOG_INFO, "carrot_hud", "renderer opened");
  } else {
    __android_log_print(ANDROID_LOG_ERROR, "carrot_hud", "renderer failed: %s", carrot_hud_error());
  }
  if (r) (*env)->ReleaseStringUTFChars(env, root, r);
  if (p) (*env)->ReleaseStringUTFChars(env, params, p);
  return (jlong)(intptr_t)handle;
}

jboolean FN(nativeFeed)(JNIEnv *env, jclass cls, jlong handle, jbyteArray data,
                                          jint len) {
  (void)cls;
  if (len < 0 || len > (*env)->GetArrayLength(env, data)) return JNI_FALSE;
  jbyte *bytes = (*env)->GetByteArrayElements(env, data, NULL);
  if (!bytes) return JNI_FALSE;
  int result = carrot_hud_feed((void *)(intptr_t)handle, (const uint8_t *)bytes, (size_t)len);
  (*env)->ReleaseByteArrayElements(env, data, bytes, JNI_ABORT);
  return result == 0 ? JNI_TRUE : JNI_FALSE;
}

jint FN(nativeNavi)(JNIEnv *env, jclass cls, jlong handle, jbyteArray data, jint len) {
  (void)cls;
  if (len < 0 || len > (*env)->GetArrayLength(env, data)) return -1;
  jbyte *bytes = (*env)->GetByteArrayElements(env, data, NULL);
  if (!bytes) return -1;
  int result = carrot_hud_navi((void *)(intptr_t)handle, (const uint8_t *)bytes, (size_t)len);
  (*env)->ReleaseByteArrayElements(env, data, bytes, JNI_ABORT);
  return result;
}

jboolean FN(nativeSetScreenMode)(JNIEnv *env, jclass cls, jlong handle, jint mode) {
  (void)env;
  (void)cls;
  return carrot_hud_set_screen_mode((void *)(intptr_t)handle, (int)mode) == 0 ? JNI_TRUE : JNI_FALSE;
}

jboolean FN(nativeRender)(JNIEnv *env, jclass cls, jlong handle,
                                            jint utc_offset_seconds, jobject buffer) {
  (void)cls;
  uint8_t *out = (uint8_t *)(*env)->GetDirectBufferAddress(env, buffer);
  jlong capacity = (*env)->GetDirectBufferCapacity(env, buffer);
  if (!out || capacity <= 0) return JNI_FALSE;
  return carrot_hud_render((void *)(intptr_t)handle, utc_offset_seconds, out, (size_t)capacity) == 0
             ? JNI_TRUE
             : JNI_FALSE;
}

jstring FN(nativeError)(JNIEnv *env, jclass cls) {
  (void)cls;
  return (*env)->NewStringUTF(env, carrot_hud_error());
}

void FN(nativeDestroy)(JNIEnv *env, jclass cls, jlong handle) {
  (void)env;
  (void)cls;
  carrot_hud_free((void *)(intptr_t)handle);
}
