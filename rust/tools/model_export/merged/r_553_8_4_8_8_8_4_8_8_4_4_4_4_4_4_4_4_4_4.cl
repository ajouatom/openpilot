#pragma OPENCL EXTENSION cl_khr_fp16 : enable
__kernel void r_553_8_4_8_8_8_4_8_8_4_4_4_4_4_4_4_4_4_4(__global float* data0_553, read_only image2d_t data1_1_16_4, read_only image2d_t data2_1_120_4, __global half* data3_12, read_only image2d_t data4_1_8_4, read_only image2d_t data5_1_24_4, __global half* data6_1, __global float* data7_3, __global float* data8_2, read_only image2d_t data9_1_16_4, read_only image2d_t data10_1_40_4, __global half* data11_1, read_only image2d_t data12_1_16_4, read_only image2d_t data13_1_40_4, __global half* data14_1, read_only image2d_t data15_1_16_4, read_only image2d_t data16_1_120_4, __global half* data17_12, read_only image2d_t data18_1_8_4, read_only image2d_t data19_1_24_4, __global half* data20_1, __global float* data21_3, __global float* data22_2, read_only image2d_t data23_1_16_4, read_only image2d_t data24_1_40_4, __global half* data25_1, read_only image2d_t data26_1_16_4, read_only image2d_t data27_1_40_4, __global half* data28_1, read_only image2d_t data29_1_8_4, read_only image2d_t data30_1_24_4, __global half* data31_1, __global float* data32_512) {
const sampler_t smp = CLK_NORMALIZED_COORDS_FALSE | CLK_ADDRESS_CLAMP | CLK_FILTER_NEAREST;
  float buf0[1];
  float buf1[1];
  float buf2[1];
  float buf3[1];
  float buf4[1];
  float buf5[1];
  float buf6[1];
  float buf7[1];
  float buf8[1];
  int idx0 = get_global_id(0); /* 553 */
  float4 cast0 = (float4)(0.0f,0.0f,0.0f,0.0f);
  int alu0 = ((idx0>>2)*40);
  bool alu1 = (idx0<12);
  int alu2 = (idx0&3);
  *(buf8+0) = 0.0f;
  for (int Ridx0 = 0; Ridx0 < 8; Ridx0++) {
    float4 val0 = read_imagef(data1_1_16_4, smp, (int2)(Ridx0,0));
    float4 val1 = (alu1?read_imagef(data2_1_120_4, smp, (int2)((alu0+(Ridx0<<2)+alu2),0)):cast0);
    *(buf8+0) = ((*(buf8+0))+(val0.x*val1.x)+(val0.y*val1.y)+(val0.z*val1.z)+(val0.w*val1.w));
  }
  *(buf0+0) = 0.0f;
  for (int Ridx2 = 0; Ridx2 < 4; Ridx2++) {
    float4 val2 = read_imagef(data4_1_8_4, smp, (int2)(Ridx2,0));
    float4 val3 = read_imagef(data5_1_24_4, smp, (int2)((Ridx2<<2),0));
    *(buf0+0) = ((*(buf0+0))+(val2.x*val3.x)+(val2.y*val3.y)+(val2.z*val3.z)+(val2.w*val3.w));
  }
  *(buf1+0) = 0.0f;
  for (int Ridx4 = 0; Ridx4 < 8; Ridx4++) {
    float4 val4 = read_imagef(data9_1_16_4, smp, (int2)(Ridx4,0));
    float4 val5 = read_imagef(data10_1_40_4, smp, (int2)((Ridx4<<2),0));
    *(buf1+0) = ((*(buf1+0))+(val4.x*val5.x)+(val4.y*val5.y)+(val4.z*val5.z)+(val4.w*val5.w));
  }
  *(buf2+0) = 0.0f;
  for (int Ridx6 = 0; Ridx6 < 8; Ridx6++) {
    float4 val6 = read_imagef(data12_1_16_4, smp, (int2)(Ridx6,0));
    float4 val7 = read_imagef(data13_1_40_4, smp, (int2)((Ridx6<<2),0));
    *(buf2+0) = ((*(buf2+0))+(val6.x*val7.x)+(val6.y*val7.y)+(val6.z*val7.z)+(val6.w*val7.w));
  }
  bool alu15 = ((19<idx0)&(idx0<32));
  *(buf7+0) = 0.0f;
  for (int Ridx8 = 0; Ridx8 < 8; Ridx8++) {
    float4 val8 = read_imagef(data15_1_16_4, smp, (int2)(Ridx8,0));
    float4 val9 = (alu15?read_imagef(data16_1_120_4, smp, (int2)(((Ridx8<<2)+alu2+alu0+-200),0)):cast0);
    *(buf7+0) = ((*(buf7+0))+(val8.x*val9.x)+(val8.y*val9.y)+(val8.z*val9.z)+(val8.w*val9.w));
  }
  *(buf3+0) = 0.0f;
  for (int Ridx10 = 0; Ridx10 < 4; Ridx10++) {
    float4 val10 = read_imagef(data18_1_8_4, smp, (int2)(Ridx10,0));
    float4 val11 = read_imagef(data19_1_24_4, smp, (int2)((Ridx10<<2),0));
    *(buf3+0) = ((*(buf3+0))+(val10.x*val11.x)+(val10.y*val11.y)+(val10.z*val11.z)+(val10.w*val11.w));
  }
  *(buf4+0) = 0.0f;
  for (int Ridx12 = 0; Ridx12 < 8; Ridx12++) {
    float4 val12 = read_imagef(data23_1_16_4, smp, (int2)(Ridx12,0));
    float4 val13 = read_imagef(data24_1_40_4, smp, (int2)((Ridx12<<2),0));
    *(buf4+0) = ((*(buf4+0))+(val12.x*val13.x)+(val12.y*val13.y)+(val12.z*val13.z)+(val12.w*val13.w));
  }
  *(buf5+0) = 0.0f;
  for (int Ridx14 = 0; Ridx14 < 8; Ridx14++) {
    float4 val14 = read_imagef(data26_1_16_4, smp, (int2)(Ridx14,0));
    float4 val15 = read_imagef(data27_1_40_4, smp, (int2)((Ridx14<<2),0));
    *(buf5+0) = ((*(buf5+0))+(val14.x*val15.x)+(val14.y*val15.y)+(val14.z*val15.z)+(val14.w*val15.w));
  }
  *(buf6+0) = 0.0f;
  for (int Ridx16 = 0; Ridx16 < 4; Ridx16++) {
    float4 val16 = read_imagef(data29_1_8_4, smp, (int2)(Ridx16,0));
    float4 val17 = read_imagef(data30_1_24_4, smp, (int2)((Ridx16<<2),0));
    *(buf6+0) = ((*(buf6+0))+(val16.x*val17.x)+(val16.y*val17.y)+(val16.z*val17.z)+(val16.w*val17.w));
  }
  half val18 = (alu1?*(data3_12+idx0):((half)(0.0f)));
  half val19 = (*(data6_1+0));
  half val20 = (*(data11_1+0));
  half val21 = (*(data14_1+0));
  half val22 = (alu15?*(data17_12+(idx0+-20)):((half)(0.0f)));
  half val23 = (*(data20_1+0));
  half val24 = (*(data25_1+0));
  half val25 = (*(data28_1+0));
  half val26 = (*(data31_1+0));
  float val27 = (*(data7_3+0));
  float val28 = (*(data7_3+1));
  float val29 = (*(data7_3+2));
  float val30 = (*(data8_2+0));
  float val31 = (*(data8_2+1));
  float val32 = (*(data21_3+0));
  float val33 = (*(data21_3+1));
  float val34 = (*(data21_3+2));
  float val35 = (*(data22_2+0));
  float val36 = (*(data22_2+1));
  float val37 = ((40<idx0)?*(data32_512+(idx0+-41)):0.0f);
  float alu31 = (alu1?((*(buf8+0))+((float)(val18))):0.0f);
  float alu32 = ((idx0==12)?((*(buf0+0))+((float)(val19))):0.0f);
  float alu33 = ((idx0==13)?val27:0.0f);
  float alu34 = ((idx0==14)?val28:0.0f);
  float alu35 = ((idx0==15)?val29:0.0f);
  float alu36 = ((idx0==16)?val30:0.0f);
  float alu37 = ((idx0==17)?val31:0.0f);
  float alu38 = ((idx0==18)?((*(buf1+0))+((float)(val20))):0.0f);
  float alu39 = ((idx0==19)?((*(buf2+0))+((float)(val21))):0.0f);
  float alu40 = (alu15?((*(buf7+0))+((float)(val22))):0.0f);
  float alu41 = ((idx0==32)?((*(buf3+0))+((float)(val23))):0.0f);
  float alu42 = ((idx0==33)?val32:0.0f);
  float alu43 = ((idx0==34)?val33:0.0f);
  float alu44 = ((idx0==35)?val34:0.0f);
  float alu45 = ((idx0==36)?val35:0.0f);
  float alu46 = ((idx0==37)?val36:0.0f);
  float alu47 = ((idx0==38)?((*(buf4+0))+((float)(val24))):0.0f);
  float alu48 = ((idx0==39)?((*(buf5+0))+((float)(val25))):0.0f);
  float alu49 = ((idx0==40)?((*(buf6+0))+((float)(val26))):0.0f);
  *(data0_553+idx0) = (alu31+alu32+alu33+alu34+alu35+alu36+alu37+alu38+alu39+alu40+alu41+alu42+alu43+alu44+alu45+alu46+alu47+alu48+alu49+val37);
}