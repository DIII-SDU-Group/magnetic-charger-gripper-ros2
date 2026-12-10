# The driver's commanded gripper state, on <namespace>/gripper_commanded
# (reliable, transient_local, KeepLast(1)), published on every change and at
# least every 1 s.
#
# GripperStatus (gripper_status) stays only what the board reports. With the
# magnetic gripper, CLOSE arms it: the board keeps reporting OPEN until a
# conducting cable enters and the gripper latches (then CLOSED). So
# command CLOSE with board_status OPEN means "armed, waiting for the cable".
#
# command stays COMMAND_UNKNOWN until the board's first valid status frame
# sets it (CLOSED -> COMMAND_CLOSE, OPEN -> COMMAND_OPEN); nothing is written
# to the board before that.

uint8 COMMAND_UNKNOWN=0
uint8 COMMAND_OPEN=1
uint8 COMMAND_CLOSE=2

# board_status when no valid board frame has been received (or the last one
# is older than the node's staleness limit); otherwise a GripperStatus value.
uint8 BOARD_STATUS_UNKNOWN=255

# When this sample was published.
builtin_interfaces/Time stamp
uint8 command
# When the commanded state last changed (adopted from the board, accepted
# from a command, or withdrawn); zero while command is COMMAND_UNKNOWN.
builtin_interfaces/Time last_command_time
uint8 board_status
# Age of the last valid board status frame at stamp; -1 if no frame yet.
float32 board_frame_age_s
# The last refused or withdrawn OPEN and why; empty when none since start.
string last_refusal_reason
