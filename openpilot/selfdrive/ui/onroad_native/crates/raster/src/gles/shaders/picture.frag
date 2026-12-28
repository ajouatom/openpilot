#version 300 es
precision highp float;
in vec2 v_local;
flat in vec2 v_size;
flat in vec4 v_source;
// 종류와 돌린 각도
flat in vec2 v_kind;
flat in vec4 v_color;
uniform sampler2D u_pictures;
out vec4 o_color;

vec4 picture() {
  if (v_kind.y == 0.0) return texelFetch(u_pictures, ivec2(v_source.xy + v_local), 0);
  // 옆 그림이 번지지 않게 가장자리 칸 가운데까지만 읽고, 끝은 부드럽게 지운다.
  vec2 inside = clamp(v_local * v_source.zw / v_size, vec2(0.5), v_source.zw - 0.5);
  vec2 edge = clamp(min(v_local, v_size - v_local) + 0.5, 0.0, 1.0);
  return texture(u_pictures, (v_source.xy + inside) / vec2(textureSize(u_pictures, 0))) * edge.x * edge.y;
}

void main() {
  vec4 texel = picture();
  if (v_kind.x > 0.5) texel = vec4(v_color.rgb * texel.a, texel.a);
  o_color = texel * v_color.a;
}
