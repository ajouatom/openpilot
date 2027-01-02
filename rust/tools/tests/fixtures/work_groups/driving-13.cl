__kernel void E_2_49152_4(__global uchar* data0_393216, __global uchar* data1_983040) {
  int idx0 = get_global_id(0); /* 49152 */
  int idx1 = get_global_id(1); /* 2 */
  int alu0 = (idx0<<2);
  int alu1 = (alu0+(idx1*786432));
  uchar val0 = (*(data1_983040+(alu1+1)));
  uchar val1 = (*(data1_983040+(alu1+2)));
  uchar val2 = (*(data1_983040+(alu1+3)));
  uchar val3 = (*(data1_983040+alu1));
  int alu2 = (alu0+(idx1*196608));
  *(data0_393216+(alu2+1)) = val0;
  *(data0_393216+(alu2+2)) = val1;
  *(data0_393216+(alu2+3)) = val2;
  *(data0_393216+alu2) = val3;
}