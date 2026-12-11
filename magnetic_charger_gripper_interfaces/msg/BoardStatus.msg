# One valid status frame of the board (protocol 2.1, PROTOCOL.md), as received:
# not averaged. Published on <namespace>/board_status (best effort) for every
# valid frame, about 1 Hz.

builtin_interfaces/Time stamp
# 0x21 (protocol 2.1; major version in the high nibble).
uint8 protocol_version
# Increments by one per frame, wraps 255 -> 0, restarts at 0 at power-on.
uint8 frame_counter
float32 battery_voltage_v
# Instantaneous charging power (the driver's charging_power topic is averaged).
float32 charging_power_w
# A ChargerStatus, ChargerOperatingMode and GripperStatus value.
uint8 charger_status
uint8 operating_mode
uint8 gripper_status
# The current the board's closed decision compares, raw 12-bit ADC units
# (mid-scale, about 2048, is zero current); 0 while the core is not sampled.
uint16 sensed_current_raw
# The flags byte, and its bits: the P&O phase is high (the high threshold
# applies), and no parameter has been set since the board powered on.
uint8 flags
bool po_phase_high
bool defaults_in_effect
