#version 300 es
layout(location = 0) in vec2 a_at;
layout(location = 1) in vec4 a_color;
uniform mat3 u_to_clip;
uniform vec2 u_size;
// 비울 자리의 가운데
uniform vec2 u_hole;
out vec2 v_map;
out vec2 v_arm;
out vec4 v_color;

void main() {
  v_map = a_at / u_size;
  v_arm = a_at - u_hole;
  v_color = a_color;
  gl_Position = vec4((u_to_clip * vec3(a_at, 1.0)).xy, 0.0, 1.0);
}
