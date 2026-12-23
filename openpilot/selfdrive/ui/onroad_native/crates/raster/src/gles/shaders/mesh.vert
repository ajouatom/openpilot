#version 300 es
layout(location = 0) in vec2 a_at;
layout(location = 1) in vec4 a_color;
uniform mat3 u_to_clip;
out vec2 v_at;
out vec4 v_color;

void main() {
  v_at = a_at;
  v_color = a_color;
  gl_Position = vec4((u_to_clip * vec3(a_at, 1.0)).xy, 0.0, 1.0);
}
