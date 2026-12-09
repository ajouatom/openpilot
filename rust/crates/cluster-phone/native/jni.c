// JNI argument handling for io.zoompilot.jetlink.hud.ClusterNative. The
// exported Java_* symbols are Rust wrappers (src/jni.rs): a cdylib exports
// only Rust symbols, and referencing these helpers keeps them linked.
#include <jni.h>
#include <stddef.h>
#include <stdint.h>

void *carrot_hud_new(const char *root, const char *params_dir, int width, int height);
int carrot_hud_feed(void *handle, const uint8_t *data, size_t len);
int carrot_hud_render(void *handle, int utc_offset_seconds, uint8_t *out, size_t capacity);
const char *carrot_hud_error(void);
void carrot_hud_free(void *handle);

#define FN(name) carrot_jni_##name

jlong FN(nativeCreate)(JNIEnv *env, jclass cls, jstring root, jstring params,
                                         jint width, jint height) {
  (void)cls;
  const char *r = (*env)->GetStringUTFChars(env, root, NULL);
  const char *p = (*env)->GetStringUTFChars(env, params, NULL);
  void *handle = (r && p) ? carrot_hud_new(r, p, width, height) : NULL;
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
