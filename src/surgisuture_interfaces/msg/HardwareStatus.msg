# Hardware communication and health status for ESP32 Master / Slave nodes.

std_msgs/Header header

uint8 ROLE_MASTER=0
uint8 ROLE_SLAVE=1

uint8 STATE_DISCONNECTED=0
uint8 STATE_CONNECTED=1
uint8 STATE_CALIBRATING=2
uint8 STATE_READY=3
uint8 STATE_FAULT=4
uint8 STATE_ESTOP=5

string device_id
uint8 role
uint8 state

bool servos_armed
bool watchdog_triggered

uint32 last_sequence_id
uint32 dropped_frames
uint32 crc_errors

float32 round_trip_ms
float32 update_rate_hz

string status_message
