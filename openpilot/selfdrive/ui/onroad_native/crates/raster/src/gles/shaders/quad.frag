#version 300 es
// 종류 번호는 stage.rs 의 kind, 식은 math.rs 와 같다.
precision highp float;
precision highp int;
in vec2 v_local;
flat in vec2 v_size;
flat in vec4 v_source;
flat in vec4 v_color;
flat in vec4 v_under;
flat in vec4 v_extra;
uniform sampler2D u_sprites;
uniform sampler2D u_pictures;
out vec4 o_color;

float rounded(vec2 p, vec2 half_size, float radius) {
  vec2 q = abs(p) - half_size + radius;
  return length(max(q, 0.0)) + min(max(q.x, q.y), 0.0) - radius;
}

float erf(float x) {
  float a = abs(x);
  float t = 1.0 + a * (0.278393 + a * (0.230389 + a * (0.000972 + a * 0.078108)));
  t *= t;
  return sign(x) * (1.0 - 1.0 / (t * t));
}

float soft(float d, float sigma) {
  return 0.5 * (1.0 - erf(d / (max(sigma, 0.01) * 1.41421356)));
}

float shape() {
  float reach = v_source.z;
  float d = rounded(v_local - v_size * 0.5, v_size * 0.5 - reach, v_source.x);
  if (v_extra.x < 0.5) return clamp(0.5 - d, 0.0, 1.0);
  if (v_extra.x < 1.5) {
    float reach_out = v_source.y * 0.5;
    return clamp(min(reach_out, d + 0.5) - max(-reach_out, d - 0.5), 0.0, 1.0);
  }
  return soft(d, v_source.y);
}

float glow() {
  const float EDGE = 0.011108997;
  vec2 u = (v_local - v_size * 0.5) / (v_size * 0.5);
  return max((exp(-4.5 * dot(u, u)) - EDGE) / (1.0 - EDGE), 0.0);
}

// 구운 그림의 경계까지 거리. 그림 밖이면 담을 수 있는 가장 먼 값이다.
float border(vec2 local) {
  float spread = v_extra.y;
  if (any(lessThan(local, vec2(0.0))) || any(greaterThanEqual(local, v_size))) return spread;
  float value = texelFetch(u_sprites, ivec2(v_source.xy + local), 0).g;
  return value * (spread + 1.0) - 1.0;
}

float under() {
  float outline = clamp(0.5 - border(v_local) + v_under.x, 0.0, 1.0) * v_under.y;
  float shadow = v_under.z > 0.0 ? soft(border(v_local - v_extra.zw) - v_under.x, v_under.w) * v_under.z : 0.0;
  return 1.0 - (1.0 - outline) * (1.0 - shadow);
}

float bolder(float c) {
  return c * (v_extra.z + 1.0) / (c * v_extra.z + 1.0);
}

vec4 picture() {
  if (v_extra.y == 0.0) return texelFetch(u_pictures, ivec2(v_source.xy + v_local), 0);
  // 옆 그림이 번지지 않게 가장자리 칸 가운데까지만 읽고, 끝은 부드럽게 지운다.
  vec2 inside = clamp(v_local * v_source.zw / v_size, vec2(0.5), v_source.zw - 0.5);
  vec2 edge = clamp(min(v_local, v_size - v_local) + 0.5, 0.0, 1.0);
  return texture(u_pictures, (v_source.xy + inside) / vec2(textureSize(u_pictures, 0))) * edge.x * edge.y;
}

void main() {
  float kind = v_extra.x;
  float alpha;
  if (kind < 2.5) alpha = shape();
  else if (kind < 3.5) alpha = glow();
  else if (kind < 4.5) alpha = bolder(texelFetch(u_sprites, ivec2(v_source.xy + v_local), 0).r);
  else if (kind < 5.5) alpha = under();
  else {
    vec4 texel = picture();
    if (kind < 6.5) {
      o_color = texel * v_color.a;
      return;
    }
    alpha = texel.a;
  }
  alpha *= v_color.a;
  o_color = vec4(v_color.rgb * alpha, alpha);
}
