# Hardware (upper) state machine, published by hw_supervisor on /hw/state (transient local).

uint8 IDLE=0
uint8 RUN=1
uint8 FAULT=2

std_msgs/Header header
uint8 state
FaultCode[] faults        # active faults (FAULT latches until /hw/reset)
string[] warnings         # e.g. "battery 11.15 V below warn 11.2 V"
float32 battery_voltage   # 10 s median [V]
