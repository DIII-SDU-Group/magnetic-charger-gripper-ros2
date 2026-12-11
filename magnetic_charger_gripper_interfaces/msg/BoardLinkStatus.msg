# The serial link to the board and the board's runtime parameters, on
# <namespace>/link_status (reliable, transient_local, KeepLast(1)), published
# on every change and at least every 1 s. Counters count since the driver
# configured.

uint8 LINK_DISCONNECTED=0
uint8 LINK_WAITING=1
uint8 LINK_OK=2
# The board sends frames of another protocol version (firmware 2.0, v1, or
# unknown): the driver writes nothing to it.
uint8 LINK_VERSION_MISMATCH=3

uint8 PARAMETERS_UNKNOWN=0
uint8 PARAMETERS_SYNCING=1
uint8 PARAMETERS_IN_SYNC=2
# Writes wait: the link is not up (no fresh status frame).
uint8 PARAMETERS_DEFERRED=3
# A write failed (no ack, a refused value); retried with a backoff.
uint8 PARAMETERS_DEGRADED=4

builtin_interfaces/Time stamp
# The protocol the driver speaks: 0x21 (2.1; major version in the high nibble).
uint8 protocol_version
uint8 link_state
string link_message
# Age of the last valid status frame; -1 if none since the port opened.
float32 last_frame_age_s

uint32 status_frames
uint32 acks
# Status frames missing from the frame counter sequence.
uint32 lost_frames
# Dropped frames: wrong checksum, wrong end byte, cut short or incomplete.
uint32 bad_checksum
uint32 bad_end
uint32 truncated
# Frames of another protocol version.
uint32 wrong_version
uint32 v1_frames
uint32 skipped_bytes
# The frame counter restarted at 0 (the board powered on again).
uint32 board_restarts

uint8 parameter_state
string parameter_message
# The last status frame's "defaults in effect" flag.
bool defaults_in_effect
# Desired and in-force values of the board parameters (PROTOCOL.md); -1 when
# not known.
int32 desired_threshold_high
int32 desired_threshold_low
int32 desired_charger_power_threshold
int32 effective_threshold_high
int32 effective_threshold_low
int32 effective_charger_power_threshold
uint32 parameter_frames_sent
uint32 parameter_acks_unsolicited
uint32 parameter_acks_malformed
uint32 parameter_syncs_completed
uint32 parameter_syncs_failed
