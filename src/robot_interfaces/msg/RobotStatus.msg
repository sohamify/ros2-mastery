# Snapshot of a robot's overall health, published periodically.
std_msgs/Header header

# Operating modes. 0 is deliberately the SAFE default (see nuance 5).
uint8 MODE_IDLE=0
uint8 MODE_TELEOP=1
uint8 MODE_AUTONOMOUS=2
uint8 MODE_ERROR=3

string        robot_name
uint8         mode
float32       battery_percentage   # 0.0 to 1.0 (same convention as BatteryState)
MotorStatus[] motors               # one entry per motor
string[]      active_warnings      # e.g. "LOW_BATTERY", "MOTOR_OVERHEAT"
uint32        uptime_sec