out vec2 v_at;
out vec2 v_from;
// 그림자가 끝나는 자리까지 남은 px. 음수면 그림 밖이다
out vec2 v_room;
// 구운 값 t 에서 외곽선은 x - y * t, 그림자는 z * t - w
flat out vec4 v_edge;
flat out vec2 v_alpha;
flat out vec4 v_color;

void main() {
  vec2 local = corner() * a_rect.zw;
  float range = a_extra.x + 1.0;
  vec2 shift = a_extra.yz;
  float tight = 0.70710678 / max(a_under.w, 0.01);
  v_at = a_source.xy + local;
  v_from = v_at - shift;
  v_room = (v_from - a_source.zw) * mix(vec2(1.0), vec2(-1.0), lessThan(shift, vec2(0.0)));
  v_edge = vec4(a_under.x + 1.5, range, range * tight, (a_under.x + 1.0) * tight);
  v_alpha = a_under.yz;
  v_color = vec4(a_color.rgb * a_color.a, a_color.a);
  put(a_rect.xy + local);
}
