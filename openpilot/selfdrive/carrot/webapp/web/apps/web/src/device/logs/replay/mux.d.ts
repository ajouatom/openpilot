declare module 'mux.js/lib/mp4/transmuxer.js' {
  type Output = { type: 'combined' | 'video' | 'audio'; initSegment: Uint8Array; data: Uint8Array };
  export class Transmuxer {
    constructor(options: { remux: boolean; keepOriginalTimestamps: boolean });
    on(name: 'data', handler: (output: Output) => void): void;
    push(bytes: Uint8Array): void;
    flush(): void;
    dispose(): void;
  }
}
