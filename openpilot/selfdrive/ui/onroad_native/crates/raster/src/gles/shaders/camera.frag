// 앞에 #version 과 VIDEO 매크로가 붙는다. program.rs 를 본다.
precision highp float;
in vec2 v_uv;
// 채도, 대비, 더하는 값, 밝기
uniform vec4 u_tone;
uniform float u_gamma;
out vec4 o_color;

#ifdef EXTERNAL
uniform samplerExternalOES u_frame;
vec3 frame() { return texture(u_frame, v_uv).rgb; }
#else
uniform sampler2D u_luma;
uniform sampler2D u_chroma;
// 줄 끝의 남는 칸을 뺀 폭의 비율. 밝기, 색
uniform vec2 u_used;
uniform vec2 u_last;
vec3 frame() {
  vec2 at = vec2(min(v_uv.x * u_used.x, u_last.x), v_uv.y);
  float y = texture(u_luma, at).r;
  at.x = min(v_uv.x * u_used.y, u_last.y);
  vec2 c = texture(u_chroma, at).rg - 128.0 / 255.0;
  return clamp(vec3(y + 1.402 * c.y, y - 0.344136 * c.x - 0.714136 * c.y, y + 1.772 * c.x), 0.0, 1.0);
}
#endif

void main() {
  vec3 c = frame();
  c = mix(vec3(dot(c, vec3(0.299, 0.587, 0.114))), c, u_tone.x);
  c = clamp(c * u_tone.y + u_tone.z, 0.0, 1.0);
  o_color = vec4(pow(c, vec3(u_gamma)) * u_tone.w, 1.0);
}
