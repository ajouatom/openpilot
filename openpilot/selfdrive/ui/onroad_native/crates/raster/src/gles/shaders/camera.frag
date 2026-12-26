// 앞에 #version 과 영상을 읽는 법(EXTERNAL, PICTURE), 색을 바꾸는 법(TONE)이 붙는다. camera.rs 를 본다.
precision highp float;
in vec2 v_uv;
#ifdef TONE
// 대비를 키우면 반정밀도의 오차도 커진다.
#define TONED highp
// 채도, 대비, 더하는 값, 밝기
uniform vec4 u_tone;
#else
#define TONED mediump
#endif
uniform TONED float u_gamma;
out mediump vec4 o_color;

#ifdef EXTERNAL
uniform mediump samplerExternalOES u_frame;
TONED vec3 frame() { return texture(u_frame, v_uv).rgb; }
#elif defined(PICTURE)
uniform mediump sampler2D u_frame;
TONED vec3 frame() { return texture(u_frame, v_uv).rgb; }
#else
uniform mediump sampler2D u_luma;
uniform mediump sampler2D u_chroma;
// 줄 끝의 남는 칸을 뺀 폭의 비율. 밝기, 색
uniform vec2 u_used;
uniform vec2 u_last;
TONED vec3 frame() {
  vec2 at = vec2(min(v_uv.x * u_used.x, u_last.x), v_uv.y);
  float y = texture(u_luma, at).r;
  at.x = min(v_uv.x * u_used.y, u_last.y);
  vec2 c = texture(u_chroma, at).rg - 128.0 / 255.0;
  return clamp(vec3(y + 1.402 * c.y, y - 0.344136 * c.x - 0.714136 * c.y, y + 1.772 * c.x), 0.0, 1.0);
}
#endif

void main() {
  TONED vec3 c = frame();
#ifdef TONE
  c = mix(vec3(dot(c, vec3(0.299, 0.587, 0.114))), c, u_tone.x);
  c = clamp(c * u_tone.y + u_tone.z, 0.0, 1.0);
#endif
  c = pow(c, vec3(u_gamma));
#ifdef TONE
  c *= u_tone.w;
#endif
  o_color = vec4(c, 1.0);
}
