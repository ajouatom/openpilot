out vec2 v_arm;
flat out vec2 v_half;
flat out float v_radius;
flat out float v_amount;
flat out float v_kind;
flat out vec4 v_color;

void main() {
  vec2 half_size = a_rect.zw * 0.5;
  vec2 arm = (corner() * 2.0 - 1.0) * half_size;
  v_arm = arm;
  v_half = half_size - a_source.z;
  v_radius = a_source.x;
  // 선이면 폭의 절반, 흐린 그림자면 거리에 곱할 값
  v_amount = a_extra.x < 1.5 ? a_source.y * 0.5 : 0.70710678 / max(a_source.y, 0.01);
  v_kind = a_extra.x;
  v_color = vec4(a_color.rgb * a_color.a, a_color.a);
  put(a_rect.xy + half_size + arm);
}
