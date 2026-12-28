in vec2 v_arm;
flat in vec2 v_half;
flat in float v_radius;
flat in float v_amount;
flat in float v_kind;
flat in vec4 v_color;
out vec4 o_color;

void main() {
  float d = rounded(v_arm, v_half, v_radius);
  float cover;
  if (v_kind < 0.5) cover = clamp(0.5 - d, 0.0, 1.0);
  else if (v_kind < 1.5) cover = clamp(min(v_amount, d + 0.5) - max(-v_amount, d - 0.5), 0.0, 1.0);
  else cover = soft(d * v_amount);
  o_color = v_color * cover;
}
