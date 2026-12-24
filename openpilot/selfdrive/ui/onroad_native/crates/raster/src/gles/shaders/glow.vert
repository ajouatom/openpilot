out vec2 v_at;
flat out vec4 v_color;

void main() {
  // 빛이 닿지 않는 네 귀를 자른 팔각형. 왼쪽에서 오른쪽으로 두 점씩 간다.
  const float CUT = 0.41421356;
  int column = gl_VertexID >> 1;
  vec2 at = vec2(column < 2 ? -1.0 : 1.0, (gl_VertexID & 1) * 2 - 1);
  at *= column == 0 || column == 3 ? vec2(1.0, CUT) : vec2(CUT, 1.0);
  vec2 arm = at * a_rect.zw * 0.5;
  // exp2(-dot) 이 exp(-4.5 u²) 이 되게 맞춘다.
  v_at = arm / a_source.xy * 2.5479652;
  v_color = vec4(a_color.rgb * a_color.a, a_color.a);
  put(a_rect.xy + a_rect.zw * 0.5 + arm);
}
