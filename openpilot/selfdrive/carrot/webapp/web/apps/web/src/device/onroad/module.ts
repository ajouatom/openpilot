// The two WebAssembly modules made from openpilot/selfdrive/carrot/vision (crates/web and crates/replay).

export type Exports = {
  memory: WebAssembly.Memory;
  abi_input(length: number): number;
  abi_trouble(): number;
  abi_trouble_len(): number;
};

/** Keeps what was loaded. A failed load is forgotten, so the next call tries again. */
export function once<T>(load: () => Promise<T>): () => Promise<T> {
  let kept: Promise<T> | undefined;
  return () => kept ??= load().catch(error => {
    kept = undefined;
    throw error;
  });
}

export async function fetchFile(url: string): Promise<Response> {
  const response = await fetch(url);
  if (!response.ok) throw new Error('Could not load ' + url + ' (' + response.status + ')');
  return response;
}

export async function compile(url: string): Promise<WebAssembly.Module> {
  const response = await fetchFile(url);
  // Streaming needs the exact content type.
  if (response.headers.get('content-type') === 'application/wasm') return WebAssembly.compileStreaming(response);
  return WebAssembly.compile(await response.arrayBuffer());
}

export function write(wasm: Exports, bytes: Uint8Array) {
  const at = wasm.abi_input(bytes.length) >>> 0;
  new Uint8Array(wasm.memory.buffer, at, bytes.length).set(bytes);
}

/** The last error the module wrote down. Readable even after it stopped with a trap. */
export function trouble(wasm: Exports): string {
  const text = new Uint8Array(wasm.memory.buffer, wasm.abi_trouble() >>> 0, wasm.abi_trouble_len());
  return new TextDecoder().decode(text) || 'The drive screen stopped';
}
