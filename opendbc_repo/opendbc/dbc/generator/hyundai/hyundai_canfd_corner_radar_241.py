#!/usr/bin/env python3
import os

if __name__ == "__main__":
  dbc_name = os.path.basename(__file__).replace(".py", ".dbc")
  hyundai_path = os.path.dirname(os.path.realpath(__file__))
  with open(os.path.join(hyundai_path, dbc_name), "w", encoding="utf-8") as f:
    f.write("""VERSION ""


NS_ :
	NS_DESC_
	CM_
	BA_DEF_
	BA_
	VAL_
	CAT_DEF_
	CAT_
	FILTER
	BA_DEF_DEF_
	EV_DATA_
	ENVVAR_DATA_
	SGTYPE_
	SGTYPE_VAL_
	BA_DEF_SGTYPE_
	BA_SGTYPE_
	SIG_TYPE_REF_
	VAL_TABLE_
	SIG_GROUP_
	SIG_VALTYPE_
	SIGTYPE_VALTYPE_
	BO_TX_BU_
	BA_DEF_REL_
	BA_REL_
	BA_DEF_DEF_REL_
	BU_SG_REL_
	BU_EV_REL_
	BU_BO_REL_
	SG_MUL_VAL_

BS_:

BU_: XXX RADAR
""")

    # 20 Hz 24-byte corner radar object slots on Bus 1 (ACAN):
    # Left bank: 0x241-0x24F (15 slots), Right bank: 0x279-0x287 (15 slots).
    # Empty slots carry OBJECT_ID=0 and LONG_DIST raw 0x7ff (-0.1 m signed).
    for addr in (*range(0x241, 0x250), *range(0x279, 0x288)):
      f.write(f"""
BO_ {addr} CORNER_RADAR_241_OBJECTS_{addr:x}: 24 RADAR
 SG_ OBJECT_ID : 24|7@1+ (1,0) [0|127] "" XXX
 SG_ OBJECT_LENGTH : 41|7@1+ (0.1,0) [0|12.7] "m" XXX
 SG_ LONG_DIST : 64|11@1- (0.1,0) [-102.4|102.3] "m" XXX
 SG_ LAT_DIST : 75|12@1- (0.05,0) [-102.4|102.35] "m" XXX
 SG_ REL_SPEED : 87|11@1- (0.1,0) [-102.4|102.3] "m/s" XXX
""")
