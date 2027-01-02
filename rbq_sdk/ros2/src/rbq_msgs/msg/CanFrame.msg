# One CAN frame on the external CAN port (/rbq/can/tx to the bus, /rbq/can/rx from the bus).
# Mirrors idl/rbq/CanFrame_.idl (FINAL extensibility). The robot passes the bytes as they are.
uint8 FLAG_FD=1     # CAN FD frame
uint8 FLAG_BRS=2    # bit-rate switch (FD only)
uint8 FLAG_EFF=4    # 29-bit id

uint64 stamp_ns     # rx only: robot wall clock (ns) when the frame was read
uint32 id
uint8 flags         # FLAG_*
uint8[<=64] data    # classic 0-8 bytes, FD 0-8, 12, 16, 20, 24, 32, 48 or 64 bytes
