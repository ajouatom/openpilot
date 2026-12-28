out vec2 v_at;
flat out float v_boldness;
flat out vec4 v_color;

void main() {
  vec2 local = corner() * a_rect.zw;
  v_at = a_source.xy + local;
  v_boldness = a_extra.x;
  v_color = vec4(a_color.rgb * a_color.a, a_color.a);
  put(a_rect.xy + local);
}
