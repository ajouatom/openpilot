#version 300 es
precision highp float;
in vec2 v_at;
flat in vec4 v_color;
out vec4 o_color;

void main() {
  // math.rs 의 glow 와 같다.
  o_color = v_color * max(exp2(-dot(v_at, v_at)) * 1.0112338 - 0.0112338, 0.0);
}
