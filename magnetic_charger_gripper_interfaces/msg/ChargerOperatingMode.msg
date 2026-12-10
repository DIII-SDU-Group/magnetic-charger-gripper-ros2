# The board's operating mode byte, published as reported (see PROTOCOL.md):
#   1  mode 1
#   2  mode 2 (charging)
#   3  mode 3 (harvesting, not charging)
#   4  transition from mode 2 to mode 3
#   5-7  open-core, entered from mode 1-3
#   8  open-core done
# 0 (OPERATING_MODE_OPEN) is not sent by the board; the simulated board
# reports it while the gripper is open.

uint8 OPERATING_MODE_OPEN = 0
uint8 OPERATING_MODE_1 = 1
uint8 OPERATING_MODE_2 = 2
uint8 OPERATING_MODE_3 = 3
uint8 OPERATING_MODE_4 = 4
uint8 OPERATING_MODE_5 = 5
uint8 OPERATING_MODE_6 = 6
uint8 OPERATING_MODE_7 = 7
uint8 OPERATING_MODE_8 = 8

uint8 operating_mode
