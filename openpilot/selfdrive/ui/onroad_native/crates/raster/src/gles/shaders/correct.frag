// 앞에 #version 이 붙는다. FETCH 면 그 자리에 이미 칠한 색을 텍스처 없이 읽는다. correct.rs 를 본다.
precision highp float;
uniform mat3 u_matrix;
uniform float u_exponent;
#ifdef FETCH
inout vec4 o_color;
vec4 painted() { return o_color; }
#else
uniform sampler2D u_frame;
out vec4 o_color;
vec4 painted() { return texelFetch(u_frame, ivec2(gl_FragCoord.xy), 0); }
#endif

void main() {
  vec4 color = painted();
  vec3 light = u_matrix * pow(color.rgb, vec3(2.2));
  o_color = vec4(pow(max(light, 0.0), vec3(u_exponent)), color.a);
}
