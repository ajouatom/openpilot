in vec2 v_at;
in vec2 v_from;
in vec2 v_room;
flat in vec4 v_edge;
flat in vec2 v_alpha;
flat in vec4 v_color;
uniform sampler2D u_sprites;
out vec4 o_color;

void main() {
  float outline = clamp(v_edge.x - v_edge.y * texelFetch(u_sprites, ivec2(v_at), 0).g, 0.0, 1.0);
  // 그림 밖은 담을 수 있는 가장 먼 거리로 본다.
  float far = min(v_room.x, v_room.y) < 0.0 ? 1.0 : texelFetch(u_sprites, ivec2(v_from), 0).g;
  float shadow = soft(v_edge.z * far - v_edge.w);
  o_color = v_color * (1.0 - (1.0 - outline * v_alpha.x) * (1.0 - shadow * v_alpha.y));
}
