std_msgs/Header header

# Research frame: x=north, y=east, z=up relative to the integration home origin.
float64 x
float64 y
float64 z

float64 vx
float64 vy
float64 vz

float64 heading
float64 distance_to_home
float64 mission_progress

bool armed
uint8 nav_state
string mission_mode
string source
