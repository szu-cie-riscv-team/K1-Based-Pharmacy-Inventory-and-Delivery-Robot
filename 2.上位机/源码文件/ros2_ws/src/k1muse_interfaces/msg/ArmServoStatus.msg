std_msgs/Header header
uint32 tick_ms
uint8[6] id
uint8[6] temperature_c
uint8[6] voltage_dv
uint8[6] fault_flags
uint16[6] current_raw
uint16[6] load_raw
# 255 means unavailable or >= 2550 ms
uint8[6] feedback_age_10ms
uint8[6] feedback_gap_count
