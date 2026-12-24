#version 300 es
// 식은 math.rs 와 같다.
precision highp float;

float rounded(vec2 p, vec2 half_size, float radius) {
  vec2 q = abs(p) - half_size + radius;
  return length(max(q, 0.0)) + min(max(q.x, q.y), 0.0) - radius;
}

// `x`는 경계까지의 거리를 흐림의 √2 배로 나눈 값이다.
float soft(float x) {
  float a = abs(x);
  float a2 = a * a;
  float t = 1.0 + a * 0.278393 + a2 * (0.230389 + a * 0.000972 + a2 * 0.078108);
  t *= t;
  float tail = 0.5 / (t * t);
  return x < 0.0 ? 1.0 - tail : tail;
}
