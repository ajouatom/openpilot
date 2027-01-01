#pragma OPENCL EXTENSION cl_khr_fp16 : enable
__kernel void pack16(write_only image2d_t data0_240_2880_4, __global uchar* data1_1382400, __global half* data2_1) {
const sampler_t smp = CLK_NORMALIZED_COORDS_FALSE | CLK_ADDRESS_CLAMP | CLK_FILTER_NEAREST;
  int col = get_global_id(0), row = get_global_id(1);
  int idx0 = row & 3, idx2 = row >> 2;
  uchar16 pixels = ((__global uchar16 *)data1_1382400)[row*90+col];
  half val4 = (*(data2_1+0));
  half alu1 = (1/val4);
  {
    int idx1 = col*4+0;
    uchar val0 = pixels.s1;
    uchar val1 = pixels.s2;
    uchar val2 = pixels.s3;
    uchar val3 = pixels.s0;
    write_imagef(data0_240_2880_4, (int2)((idx0+(idx1<<3)),idx2), (float4)(((float)((((half)(val3))*alu1))),((float)((((half)(val0))*alu1))),((float)((((half)(val1))*alu1))),((float)((((half)(val2))*alu1)))));
  }
  {
    int idx1 = col*4+1;
    uchar val0 = pixels.s5;
    uchar val1 = pixels.s6;
    uchar val2 = pixels.s7;
    uchar val3 = pixels.s4;
    write_imagef(data0_240_2880_4, (int2)((idx0+(idx1<<3)),idx2), (float4)(((float)((((half)(val3))*alu1))),((float)((((half)(val0))*alu1))),((float)((((half)(val1))*alu1))),((float)((((half)(val2))*alu1)))));
  }
  {
    int idx1 = col*4+2;
    uchar val0 = pixels.s9;
    uchar val1 = pixels.sa;
    uchar val2 = pixels.sb;
    uchar val3 = pixels.s8;
    write_imagef(data0_240_2880_4, (int2)((idx0+(idx1<<3)),idx2), (float4)(((float)((((half)(val3))*alu1))),((float)((((half)(val0))*alu1))),((float)((((half)(val1))*alu1))),((float)((((half)(val2))*alu1)))));
  }
  {
    int idx1 = col*4+3;
    uchar val0 = pixels.sd;
    uchar val1 = pixels.se;
    uchar val2 = pixels.sf;
    uchar val3 = pixels.sc;
    write_imagef(data0_240_2880_4, (int2)((idx0+(idx1<<3)),idx2), (float4)(((float)((((half)(val3))*alu1))),((float)((((half)(val0))*alu1))),((float)((((half)(val1))*alu1))),((float)((((half)(val2))*alu1)))));
  }
}
