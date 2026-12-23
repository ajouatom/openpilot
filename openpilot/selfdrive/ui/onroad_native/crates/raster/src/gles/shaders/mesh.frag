#version 300 es
precision highp float;
in vec2 v_at;
in vec4 v_color;
uniform vec2 u_size;
uniform sampler2D u_thin;
uniform float u_strength;
// 가운데 x, y 와 절반 폭, 절반 높이
uniform vec4 u_hole;
// 모서리 반지름, 비우는 정도
uniform vec2 u_hole_edge;
out vec4 o_color;

float rounded(vec2 p, vec2 half_size, float radius) {
  vec2 q = abs(p) - half_size + radius;
  return length(max(q, 0.0)) + min(max(q.x, q.y), 0.0) - radius;
}

void main() {
  float keep = 1.0;
  if (u_strength > 0.0) keep -= u_strength * texture(u_thin, v_at / u_size).r;
  if (u_hole_edge.y > 0.0) {
    float d = rounded(v_at - u_hole.xy, u_hole.zw, u_hole_edge.x);
    keep *= 1.0 - u_hole_edge.y * clamp(0.5 - d, 0.0, 1.0);
  }
  o_color = v_color * keep;
}
