#version 300 es
uniform mat3 u_to_clip;
// 그릴 범위와 영상을 놓을 자리. x, y, w, h
uniform vec4 u_clip;
uniform vec4 u_video;
out vec2 v_uv;

void main() {
  vec2 at = u_clip.xy + vec2(gl_VertexID & 1, gl_VertexID >> 1) * u_clip.zw;
  v_uv = (at - u_video.xy) / u_video.zw;
  gl_Position = vec4((u_to_clip * vec3(at, 1.0)).xy, 0.0, 1.0);
}
