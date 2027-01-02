__kernel void E_327680_3(__global uchar* data0_983040, __global uchar* data1_983040) {
  int idx0 = get_global_id(0); /* 327680 */
  int alu0 = (idx0*3);
  int alu1 = (alu0+1);
  uchar val0 = (*(data1_983040+alu1));
  int alu2 = (alu0+2);
  uchar val1 = (*(data1_983040+alu2));
  uchar val2 = (*(data1_983040+alu0));
  *(data0_983040+alu1) = val0;
  *(data0_983040+alu2) = val1;
  *(data0_983040+alu0) = val2;
}