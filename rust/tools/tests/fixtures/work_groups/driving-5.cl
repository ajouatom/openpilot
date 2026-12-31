__kernel void E_196608_5n1(__global uchar* data0_983040, __global uchar* data1_983040, __global uchar* data2_393216) {
  int idx0 = get_global_id(0); /* 196608 */
  int alu0 = (idx0+196608);
  uchar val0 = (*(data1_983040+alu0));
  int alu1 = (idx0+393216);
  uchar val1 = (*(data1_983040+alu1));
  int alu2 = (idx0+589824);
  uchar val2 = (*(data1_983040+alu2));
  int alu3 = (idx0+786432);
  uchar val3 = (*(data1_983040+alu3));
  uchar val4 = (*(data2_393216+alu0));
  *(data0_983040+idx0) = val0;
  *(data0_983040+alu0) = val1;
  *(data0_983040+alu1) = val2;
  *(data0_983040+alu2) = val3;
  *(data0_983040+alu3) = val4;
}