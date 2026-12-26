declare module 'seek-bzip' {
  type Source = {
    readByte(): number;
    read(buffer: Uint8Array, offset: number, length: number): number;
  };
  const Bunzip: {
    decode(source: Source, sink: { writeByte(value: number): void }): void;
  };
  export default Bunzip;
}
