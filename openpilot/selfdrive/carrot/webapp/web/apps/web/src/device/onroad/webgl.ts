// The JavaScript half of onroad_native/crates/webgl: the "gl" imports of the onroad WebAssembly module.
// Names and argument order match crates/webgl/src/js.rs; change both together.
//
// Rust holds WebGL objects as numbers, 0 meaning none. The object table outlives a lost context, so after
// `webglcontextrestored` the module only has to drop its Renderer and build a new Stage and Renderer.
//
// The caller uploads the camera picture itself, into a texture it registered with `texture`. Rust reads row 0 as
// the top of the picture: leave UNPACK_FLIP_Y_WEBGL and UNPACK_PREMULTIPLY_ALPHA_WEBGL off (the default). They
// would also apply to what Rust uploads. Texture bindings are not preserved across a draw in either direction.

type Handle =
  | WebGLBuffer | WebGLFramebuffer | WebGLProgram | WebGLShader | WebGLTexture | WebGLUniformLocation | WebGLVertexArrayObject
  | null;

export interface Gl {
  /** Goes into the import object of `WebAssembly.instantiate` as it is. */
  imports: { gl: WebAssembly.ModuleImports };
  /** Gives a texture made in JavaScript a number for Rust. */
  texture(texture: WebGLTexture): number;
  /** Takes that number back. The texture itself is not deleted. */
  forget(id: number): void;
}

export function createGl(context: WebGL2RenderingContext, memory: () => WebAssembly.Memory): Gl {
  const gl = context;
  const handles: Handle[] = [null];
  const unused: number[] = [];
  // Uniform locations have no delete call of their own; they go with their program.
  const locations = new Map<number, number[]>();
  const decoder = new TextDecoder();
  const encoder = new TextEncoder();

  let buffer: ArrayBuffer | null = null;
  let bytes = new Uint8Array();
  let floats = new Float32Array();

  // Growing the memory detaches the old buffer, so every call that reads it starts here.
  const look = () => {
    const now = memory().buffer;
    if (now === buffer) return;
    buffer = now;
    bytes = new Uint8Array(now);
    floats = new Float32Array(now);
  };

  const keep = (handle: Handle): number => {
    if (!handle) return 0;
    const id = unused.pop() ?? handles.length;
    handles[id] = handle;
    return id;
  };
  const drop = (id: number) => {
    if (!handles[id]) return;
    handles[id] = null;
    unused.push(id);
  };
  // Rust's types keep the kinds apart, so the number is trusted to be of the kind asked for.
  const of = <T extends Handle>(id: number) => handles[id] as T;

  const read = (at: number, length: number) => {
    look();
    return decoder.decode(bytes.subarray(at >>> 0, (at >>> 0) + length));
  };
  const write = (text: string | null | undefined, at: number, room: number) => {
    look();
    return encoder.encodeInto(text ?? '', bytes.subarray(at >>> 0, (at >>> 0) + room)).written;
  };

  const imports = {
    is_lost: () => Number(gl.isContextLost()),
    get_error: () => gl.getError(),

    active_texture: (unit: number) => gl.activeTexture(unit),
    attach_shader: (program: number, shader: number) => gl.attachShader(of<WebGLProgram>(program), of<WebGLShader>(shader)),
    bind_buffer: (target: number, id: number) => gl.bindBuffer(target, of<WebGLBuffer | null>(id)),
    bind_framebuffer: (target: number, id: number) => gl.bindFramebuffer(target, of<WebGLFramebuffer | null>(id)),
    bind_texture: (target: number, id: number) => gl.bindTexture(target, of<WebGLTexture | null>(id)),
    bind_vertex_array: (id: number) => gl.bindVertexArray(of<WebGLVertexArrayObject | null>(id)),
    blend_func: (source: number, destination: number) => gl.blendFunc(source, destination),
    buffer_data: (target: number, at: number, length: number, usage: number) => {
      // A source length of 0 would mean "to the end of the memory".
      if (length === 0) return gl.bufferData(target, 0, usage);
      look();
      gl.bufferData(target, bytes, usage, at >>> 0, length);
    },
    clear: (mask: number) => gl.clear(mask),
    clear_color: (r: number, g: number, b: number, a: number) => gl.clearColor(r, g, b, a),
    compile_shader: (id: number) => gl.compileShader(of<WebGLShader>(id)),
    create_buffer: () => keep(gl.createBuffer()),
    create_program: () => keep(gl.createProgram()),
    create_shader: (kind: number) => keep(gl.createShader(kind)),
    create_texture: () => keep(gl.createTexture()),
    create_vertex_array: () => keep(gl.createVertexArray()),
    delete_buffer: (id: number) => {
      gl.deleteBuffer(of<WebGLBuffer>(id));
      drop(id);
    },
    delete_program: (id: number) => {
      gl.deleteProgram(of<WebGLProgram>(id));
      locations.get(id)?.forEach(drop);
      locations.delete(id);
      drop(id);
    },
    delete_shader: (id: number) => {
      gl.deleteShader(of<WebGLShader>(id));
      drop(id);
    },
    delete_texture: (id: number) => {
      gl.deleteTexture(of<WebGLTexture>(id));
      drop(id);
    },
    delete_vertex_array: (id: number) => {
      gl.deleteVertexArray(of<WebGLVertexArrayObject>(id));
      drop(id);
    },
    detach_shader: (program: number, shader: number) => gl.detachShader(of<WebGLProgram>(program), of<WebGLShader>(shader)),
    disable: (what: number) => gl.disable(what),
    draw_arrays: (mode: number, first: number, count: number) => gl.drawArrays(mode, first, count),
    draw_arrays_instanced: (mode: number, first: number, count: number, instances: number) =>
      gl.drawArraysInstanced(mode, first, count, instances),
    draw_elements: (mode: number, count: number, kind: number, offset: number) => gl.drawElements(mode, count, kind, offset),
    enable: (what: number) => gl.enable(what),
    enable_vertex_attrib_array: (slot: number) => gl.enableVertexAttribArray(slot),
    link_program: (id: number) => gl.linkProgram(of<WebGLProgram>(id)),
    pixel_store_i32: (name: number, value: number) => gl.pixelStorei(name, value),
    program_log: (id: number, at: number, room: number) => write(gl.getProgramInfoLog(of<WebGLProgram>(id)), at, room),
    program_parameter: (id: number, name: number) => Number(gl.getProgramParameter(of<WebGLProgram>(id), name)),
    scissor: (x: number, y: number, width: number, height: number) => gl.scissor(x, y, width, height),
    shader_log: (id: number, at: number, room: number) => write(gl.getShaderInfoLog(of<WebGLShader>(id)), at, room),
    shader_source: (id: number, at: number, length: number) => gl.shaderSource(of<WebGLShader>(id), read(at, length)),
    shader_status: (id: number) => Number(gl.getShaderParameter(of<WebGLShader>(id), gl.COMPILE_STATUS)),
    tex_parameter_i32: (target: number, name: number, value: number) => gl.texParameteri(target, name, value),
    tex_storage_2d: (target: number, levels: number, format: number, width: number, height: number) =>
      gl.texStorage2D(target, levels, format, width, height),
    tex_sub_image: (
      target: number, level: number, x: number, y: number, width: number, height: number, layout: number, kind: number, at: number,
    ) => {
      look();
      gl.texSubImage2D(target, level, x, y, width, height, layout, kind, bytes, at >>> 0);
    },
    uniform_1f: (place: number, x: number) => gl.uniform1f(of<WebGLUniformLocation | null>(place), x),
    uniform_1i: (place: number, x: number) => gl.uniform1i(of<WebGLUniformLocation | null>(place), x),
    uniform_2f: (place: number, x: number, y: number) => gl.uniform2f(of<WebGLUniformLocation | null>(place), x, y),
    uniform_4f: (place: number, x: number, y: number, z: number, w: number) =>
      gl.uniform4f(of<WebGLUniformLocation | null>(place), x, y, z, w),
    uniform_location: (program: number, at: number, length: number) => {
      const id = keep(gl.getUniformLocation(of<WebGLProgram>(program), read(at, length)));
      if (id) locations.set(program, [...(locations.get(program) ?? []), id]);
      return id;
    },
    uniform_matrix_3f: (place: number, transpose: number, at: number) => {
      look();
      gl.uniformMatrix3fv(of<WebGLUniformLocation | null>(place), transpose !== 0, floats, at >>> 2, 9);
    },
    uniform_name: (program: number, index: number, at: number, room: number) =>
      write(gl.getActiveUniform(of<WebGLProgram>(program), index)?.name, at, room),
    use_program: (id: number) => gl.useProgram(of<WebGLProgram | null>(id)),
    vertex_attrib_divisor: (slot: number, divisor: number) => gl.vertexAttribDivisor(slot, divisor),
    vertex_attrib_pointer: (slot: number, size: number, kind: number, normalized: number, stride: number, offset: number) =>
      gl.vertexAttribPointer(slot, size, kind, normalized !== 0, stride, offset),
    viewport: (x: number, y: number, width: number, height: number) => gl.viewport(x, y, width, height),
  };

  return { imports: { gl: imports }, texture: keep, forget: drop };
}
