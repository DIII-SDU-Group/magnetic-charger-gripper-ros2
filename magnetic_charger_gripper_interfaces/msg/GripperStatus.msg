# The gripper state the board reports in its status frame
# (gripper status byte; see PROTOCOL.md).
#
# The board derives CLOSED from the current it senses through the gripper;
# it has no mechanical latch sensor. A single CLOSED is therefore not proof
# that the gripper holds a conductor: consumers must debounce and verify it.

uint8 GRIPPER_STATUS_OPEN = 0
uint8 GRIPPER_STATUS_CLOSED = 1

uint8 gripper_status
