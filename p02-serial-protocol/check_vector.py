import sys, binascii
from cobs import cobs

wire = bytes.fromhex(" ".join(sys.argv[1:]))
assert wire[-1] == 0, "frame must end with the 0x00 delimiter"
assert 0 not in wire[:-1], "0x00 must not appear inside the frame"
raw = cobs.decode(wire[:-1])
crc = binascii.crc_hqx(raw[:18], 0xFFFF)
stored = raw[18] | (raw[19] << 8)
print("raw length:", len(raw), "(should be 20)")
print("raw bytes :", raw.hex(" "))
print("type      :", hex(raw[0]), "(should be 0x1)")
print("crc calc  :", hex(crc), " stored:", hex(stored), " match:", crc == stored)