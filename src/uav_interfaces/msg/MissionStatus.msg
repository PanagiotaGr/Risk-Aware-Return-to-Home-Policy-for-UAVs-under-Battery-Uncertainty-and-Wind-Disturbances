std_msgs/Header header

# IDLE, TAKEOFF, MISSION, HOLD, RETURN_HOME, DIVERT, EMERGENCY_LAND, LANDING, POWER_LOST, FINISHED
string phase
# Empty until finished: HOME_LANDED, ALTERNATE_LANDED, EMERGENCY_LANDED, OFF_SITE_LANDED, BATTERY_DEPLETED, TIMEOUT
string outcome
# Why the vehicle left the mission, for example mission_complete or RETURN_HOME_DIRECT
string recovery_reason

uint32 waypoint_index
uint32 waypoint_count
float64 mission_progress
bool finished
