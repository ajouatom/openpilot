in vec2 v_map;
in vec2 v_arm;
in vec4 v_color;
uniform sampler2D u_thin;
uniform float u_strength;
// 비울 자리의 절반 폭과 높이, 모서리 반지름, 비우는 정도
uniform vec4 u_edge;
out vec4 o_color;

void main() {
  float keep = 1.0 - u_strength * texture(u_thin, v_map).r;
  // 비울 자리는 작아서 거의 모든 px 이 셈을 건너뛴다. 여기서 끝내지 않고 조건 안에 넣으면 컴파일러가 늘 셈하게 편다.
  vec2 past = abs(v_arm) - u_edge.xy;
  if (u_edge.w <= 0.0 || max(past.x, past.y) >= 0.5) {
    o_color = v_color * keep;
    return;
  }
  keep *= 1.0 - u_edge.w * clamp(0.5 - rounded(v_arm, u_edge.xy, u_edge.z), 0.0, 1.0);
  o_color = v_color * keep;
}
