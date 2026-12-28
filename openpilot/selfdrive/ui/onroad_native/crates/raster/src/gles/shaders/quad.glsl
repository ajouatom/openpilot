#version 300 es
// 네모를 칠하는 셰이더들이 함께 쓰는 머리. 속성은 batch.rs 의 Instance 와 같다.
layout(location = 0) in vec4 a_rect;
layout(location = 1) in vec4 a_color;
layout(location = 2) in vec4 a_source;
layout(location = 3) in vec4 a_under;
layout(location = 4) in vec4 a_extra;
uniform mat3 u_to_clip;

vec2 corner() { return vec2(gl_VertexID & 1, gl_VertexID >> 1); }

void put(vec2 at) { gl_Position = vec4((u_to_clip * vec3(at, 1.0)).xy, 0.0, 1.0); }
