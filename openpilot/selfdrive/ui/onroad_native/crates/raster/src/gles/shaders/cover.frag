#version 300 es
precision highp float;
in vec2 v_at;
flat in float v_boldness;
flat in vec4 v_color;
uniform sampler2D u_sprites;
out vec4 o_color;

void main() {
  float c = texelFetch(u_sprites, ivec2(v_at), 0).r;
  o_color = v_color * (c * (v_boldness + 1.0) / (c * v_boldness + 1.0));
}
