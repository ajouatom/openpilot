#version 300 es
layout(location = 0) in vec4 a_rect;
layout(location = 1) in vec4 a_source;
layout(location = 2) in vec4 a_color;
layout(location = 3) in vec4 a_under;
layout(location = 4) in vec4 a_extra;
uniform mat3 u_to_clip;
// 네모의 왼쪽 위에서 잰 px
out vec2 v_local;
flat out vec2 v_size;
flat out vec4 v_source;
flat out vec4 v_color;
flat out vec4 v_under;
flat out vec4 v_extra;

void main() {
  vec2 corner = vec2(gl_VertexID & 1, gl_VertexID >> 1);
  v_local = corner * a_rect.zw;
  v_size = a_rect.zw;
  v_source = a_source;
  v_color = a_color;
  v_under = a_under;
  v_extra = a_extra;
  vec2 at = a_rect.xy + v_local;
  if (a_extra.x > 5.5 && a_extra.y != 0.0) {
    vec2 center = a_rect.xy + a_rect.zw * 0.5;
    vec2 arm = at - center;
    float s = sin(a_extra.y), c = cos(a_extra.y);
    at = center + vec2(arm.x * c - arm.y * s, arm.x * s + arm.y * c);
  }
  gl_Position = vec4((u_to_clip * vec3(at, 1.0)).xy, 0.0, 1.0);
}
