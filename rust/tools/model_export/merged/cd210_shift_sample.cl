// Replaces six CD210 calls that move the image queues: shift both queues by one frame through a scratch buffer,
// append the new frame, then copy frames 0 and 4 to the model input. In place: an item reads and writes only its
// own pixel of its own camera, so no other item can see a half moved queue.
__kernel void cd210_shift_sample(__global uchar* out_a, __global uchar* out_b, __global uchar* q_a, __global uchar* q_b,
                                 __global uchar* warped) {
  const uint size = 196608u, x = get_global_id(0), cam = get_global_id(1);
  __global uchar* q = cam ? q_b : q_a;
  __global uchar* out = cam ? out_b : out_a;
  const uchar a = q[x+size], b = q[x+2u*size], c = q[x+3u*size], d = q[x+4u*size], now = warped[cam*size+x];
  q[x] = a;
  q[x+size] = b;
  q[x+2u*size] = c;
  q[x+3u*size] = d;
  q[x+4u*size] = now;
  out[x] = a;
  out[x+size] = now;
}
