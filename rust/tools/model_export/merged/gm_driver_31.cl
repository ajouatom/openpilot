__kernel void gm_driver_31(write_only image2d_t data0_1_128_4, read_only image2d_t data1_1_320_4, read_only image2d_t data2_128_1280_4, read_only image2d_t data3_1_128_4) {
const sampler_t smp = CLK_NORMALIZED_COORDS_FALSE | CLK_ADDRESS_CLAMP | CLK_FILTER_NEAREST;
  float buf0[4];
  float buf1[4];
  __attribute__ ((aligned (16))) __local float buf2[256];
  int gidx0 = (get_group_id(0)*4+get_local_id(0)/16); /* 128 */
  int lidx0 = (get_local_id(0)%16); /* 16 */
  *(buf0+0) = 0.0f;
  *(buf0+1) = 0.0f;
  *(buf0+2) = 0.0f;
  *(buf0+3) = 0.0f;
  for (int Ridx0 = 0; Ridx0 < 20; Ridx0++) {
    float4 val0 = read_imagef(data1_1_320_4, smp, (int2)(((lidx0*20)+Ridx0),0));
    int alu4 = ((lidx0*80)+(Ridx0<<2));
    float4 val1 = read_imagef(data2_128_1280_4, smp, (int2)((alu4+1),gidx0));
    float4 val2 = read_imagef(data2_128_1280_4, smp, (int2)((alu4+2),gidx0));
    float4 val3 = read_imagef(data2_128_1280_4, smp, (int2)((alu4+3),gidx0));
    float4 val4 = read_imagef(data2_128_1280_4, smp, (int2)(alu4,gidx0));
    *(buf0+0) = ((*(buf0+0))+(val0.x*val4.x)+(val0.y*val4.y)+(val0.z*val4.z)+(val0.w*val4.w));
    *(buf0+1) = ((*(buf0+1))+(val0.x*val1.x)+(val0.y*val1.y)+(val0.z*val1.z)+(val0.w*val1.w));
    *(buf0+2) = ((*(buf0+2))+(val0.x*val2.x)+(val0.y*val2.y)+(val0.z*val2.z)+(val0.w*val2.w));
    *(buf0+3) = ((*(buf0+3))+(val0.x*val3.x)+(val0.y*val3.y)+(val0.z*val3.z)+(val0.w*val3.w));
  }
  *((__local float4*)((buf2+(get_local_id(0)/16)*64+(lidx0<<2)))) = (float4)((*(buf0+0)),(*(buf0+1)),(*(buf0+2)),(*(buf0+3)));
  barrier(CLK_LOCAL_MEM_FENCE);
  *(buf1+0) = 0.0f;
  *(buf1+1) = 0.0f;
  *(buf1+2) = 0.0f;
  *(buf1+3) = 0.0f;
  for (int Ridx105 = 0; Ridx105 < 16; Ridx105++) {
    float4 val5 = (*((__local float4*)((buf2+(get_local_id(0)/16)*64+(Ridx105<<2)))));
    *(buf1+0) = ((*(buf1+0))+val5.x);
    *(buf1+1) = ((*(buf1+1))+val5.y);
    *(buf1+2) = ((*(buf1+2))+val5.z);
    *(buf1+3) = ((*(buf1+3))+val5.w);
  }
  float4 val6 = read_imagef(data3_1_128_4, smp, (int2)(gidx0,0));
  if ((lidx0==0)) {
    write_imagef(data0_1_128_4, (int2)(gidx0,0), (float4)(((*(buf1+0))+val6.x),((*(buf1+1))+val6.y),((*(buf1+2))+val6.z),((*(buf1+3))+val6.w)));
  }
}