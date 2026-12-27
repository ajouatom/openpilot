// 앞에 #version 이 붙는다. 화면 그림을 NV12 의 바이트로 적는다. 한 점이 네 바이트다. copy.rs 를 본다.
precision highp float;
#ifdef EXTERNAL
uniform samplerExternalOES u_screen;
#else
uniform sampler2D u_screen;
#endif
uniform vec2 u_size;
uniform float u_chroma_row;
uniform mat3 u_place;
#ifdef CORRECTED
uniform mat3 u_matrix;
uniform float u_exponent;
#endif
out vec4 o_bytes;

// 영상의 px 자리에 있는 색. 줄 끝의 빈칸은 가장자리 색으로 채운다.
vec3 color(float x, float y) {
  vec2 at = min(vec2(x, y) / u_size, 1.0);
  vec3 found = texture(u_screen, (u_place * vec3(at, 1.0)).xy).rgb;
#ifdef CORRECTED
  found = pow(max(u_matrix * pow(found, vec3(u_exponent)), 0.0), vec3(1.0 / 2.2));
#endif
  return found;
}

// BT.709, 16 ~ 235
float luma(vec3 rgb) { return dot(rgb, vec3(0.2126, 0.7152, 0.0722)); }
float bright(float x, float y) { return (16.0 + 219.0 * luma(color(x, y))) / 255.0; }
vec2 tint(float x, float y) {
  vec3 rgb = color(x, y);
  return (128.0 + 224.0 * (rgb.br - luma(rgb)) / vec2(1.8556, 1.5748)) / 255.0;
}

void main() {
  vec2 cell = floor(gl_FragCoord.xy);
  float x = cell.x * 4.0;
  if (cell.y < u_chroma_row) {
    float y = cell.y + 0.5;
    o_bytes = vec4(bright(x + 0.5, y), bright(x + 1.5, y), bright(x + 2.5, y), bright(x + 3.5, y));
  } else {
    float y = (cell.y - u_chroma_row) * 2.0 + 1.0;
    o_bytes = vec4(tint(x + 1.0, y), tint(x + 3.0, y));
  }
}
