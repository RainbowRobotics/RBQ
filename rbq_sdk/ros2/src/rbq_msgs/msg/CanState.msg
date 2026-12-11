# External CAN port state, 10 Hz on /rbq/can/state. Mirrors idl/rbq/CanState_.idl.
uint8 REJECT_OK=0
uint8 REJECT_BAD_VALUE=1
uint8 REJECT_ARM_ATTACHED=2
uint8 REJECT_LINK_FAILED=3
uint8 BUS_ACTIVE=0
uint8 BUS_WARNING=1
uint8 BUS_PASSIVE=2
uint8 BUS_OFF=3

bool active         # the port is open to the user
bool link_ok        # the link came up with the setting below
uint8 reject        # REJECT_*: result of the last setting change (operator app)
uint8 bus_state     # BUS_*
uint8 tec
uint8 rec
bool fd
uint32 bitrate
uint32 dbitrate
uint32 restart_ms
uint32 rx           # frames since the port was opened
uint32 tx
uint32 err          # error frames
uint32 bus_off
uint32 rx_dropped   # frames lost inside the robot (queue full)
uint32 tx_dropped
