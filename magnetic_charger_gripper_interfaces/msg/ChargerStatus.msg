# The charger state the board reports in its status frame
# (charger status byte; see PROTOCOL.md).

uint8 CHARGER_STATUS_DISABLED = 0
uint8 CHARGER_STATUS_CHARGING = 1
uint8 CHARGER_STATUS_FULLY_CHARGED = 2

uint8 charger_status
