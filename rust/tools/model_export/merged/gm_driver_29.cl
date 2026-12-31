__kernel void gm_driver_29(write_only image2d_t data0_1_240_4, read_only image2d_t data1_1_3264_4, read_only image2d_t data2_240_192_4, read_only image2d_t data3_1_240_4) {
const sampler_t smp = CLK_NORMALIZED_COORDS_FALSE | CLK_ADDRESS_CLAMP | CLK_FILTER_NEAREST;
  float buf0[4];
  float buf1[4];
  float buf2[4];
  __attribute__ ((aligned (16))) __local float buf3[256];
  int gidx0 = (get_group_id(0)*4+get_local_id(0)/16); /* 240 */
  float4 val0 = read_imagef(data3_1_240_4, smp, (int2)(gidx0,0));
  int lidx0 = (get_local_id(0)%16); /* 16 */
  *(buf1+0) = 0.0f;
  *(buf1+1) = 0.0f;
  *(buf1+2) = 0.0f;
  *(buf1+3) = 0.0f;
  for (int Ridx2 = 0; Ridx2 < 6; Ridx2++) {
    *(buf0+0) = 0.0f;
    *(buf0+1) = 0.0f;
    *(buf0+2) = 0.0f;
    *(buf0+3) = 0.0f;
    for (int Ridx0 = 0; Ridx0 < 32; Ridx0++) {
      float4 val1 = read_imagef(data1_1_3264_4, smp, (int2)(((lidx0*204)+(Ridx2*34)+Ridx0),0));
      int alu8 = (Ridx0<<2);
      float4 val2 = read_imagef(data2_240_192_4, smp, (int2)((alu8+1),gidx0));
      float4 val3 = read_imagef(data2_240_192_4, smp, (int2)((alu8+2),gidx0));
      float4 val4 = read_imagef(data2_240_192_4, smp, (int2)((alu8+3),gidx0));
      float4 val5 = read_imagef(data2_240_192_4, smp, (int2)(alu8,gidx0));
      *(buf0+0) = ((*(buf0+0))+(val1.x*val5.x)+(val1.y*val2.x)+(val1.z*val3.x)+(val1.w*val4.x));
      *(buf0+1) = ((*(buf0+1))+(val1.x*val5.y)+(val1.y*val2.y)+(val1.z*val3.y)+(val1.w*val4.y));
      *(buf0+2) = ((*(buf0+2))+(val1.x*val5.z)+(val1.y*val2.z)+(val1.z*val3.z)+(val1.w*val4.z));
      *(buf0+3) = ((*(buf0+3))+(val1.x*val5.w)+(val1.y*val2.w)+(val1.z*val3.w)+(val1.w*val4.w));
    }
    float alu14 = ((*(buf0+0))+val0.x);
    float alu15 = ((*(buf0+1))+val0.y);
    float alu16 = ((*(buf0+2))+val0.z);
    float alu17 = ((*(buf0+3))+val0.w);
    *(buf1+0) = ((*(buf1+0))+((1/(1.0f+exp2(((alu14+(0.044715f*alu14*alu14*alu14))*-2.302208198144325f))))*alu14));
    *(buf1+1) = ((*(buf1+1))+((1/(1.0f+exp2(((alu15+(0.044715f*alu15*alu15*alu15))*-2.302208198144325f))))*alu15));
    *(buf1+2) = ((*(buf1+2))+((1/(1.0f+exp2(((alu16+(0.044715f*alu16*alu16*alu16))*-2.302208198144325f))))*alu16));
    *(buf1+3) = ((*(buf1+3))+((1/(1.0f+exp2(((alu17+(0.044715f*alu17*alu17*alu17))*-2.302208198144325f))))*alu17));
  }
  *((__local float4*)((buf3+(get_local_id(0)/16)*64+(lidx0<<2)))) = (float4)((*(buf1+0)),(*(buf1+1)),(*(buf1+2)),(*(buf1+3)));
  barrier(CLK_LOCAL_MEM_FENCE);
  *(buf2+0) = 0.0f;
  *(buf2+1) = 0.0f;
  *(buf2+2) = 0.0f;
  *(buf2+3) = 0.0f;
  for (int Ridx107 = 0; Ridx107 < 16; Ridx107++) {
    float4 val6 = (*((__local float4*)((buf3+(get_local_id(0)/16)*64+(Ridx107<<2)))));
    *(buf2+0) = ((*(buf2+0))+val6.x);
    *(buf2+1) = ((*(buf2+1))+val6.y);
    *(buf2+2) = ((*(buf2+2))+val6.z);
    *(buf2+3) = ((*(buf2+3))+val6.w);
  }
  if ((lidx0==0)) {
    write_imagef(data0_1_240_4, (int2)(gidx0,0), (float4)(((*(buf2+0))*0.010416666666666666f),((*(buf2+1))*0.010416666666666666f),((*(buf2+2))*0.010416666666666666f),((*(buf2+3))*0.010416666666666666f)));
  }
}