out vec2 v_local;
flat out vec2 v_size;
flat out vec4 v_source;
flat out vec2 v_kind;
flat out vec4 v_color;

void main() {
  v_local = corner() * a_rect.zw;
  v_size = a_rect.zw;
  v_source = a_source;
  v_kind = a_extra.xy;
  v_color = a_color;
  vec2 center = a_rect.xy + a_rect.zw * 0.5;
  vec2 arm = a_rect.xy + v_local - center;
  float s = sin(a_extra.y), c = cos(a_extra.y);
  put(a_extra.y == 0.0 ? a_rect.xy + v_local : center + vec2(arm.x * c - arm.y * s, arm.x * s + arm.y * c));
}
