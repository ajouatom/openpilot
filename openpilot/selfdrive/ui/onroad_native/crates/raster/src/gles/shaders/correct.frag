#version 300 es
precision highp float;
uniform sampler2D u_frame;
uniform mat3 u_matrix;
uniform float u_exponent;
out vec4 o_color;

void main() {
  vec4 color = texelFetch(u_frame, ivec2(gl_FragCoord.xy), 0);
  vec3 light = u_matrix * pow(color.rgb, vec3(2.2));
  o_color = vec4(pow(max(light, 0.0), vec3(u_exponent)), color.a);
}
