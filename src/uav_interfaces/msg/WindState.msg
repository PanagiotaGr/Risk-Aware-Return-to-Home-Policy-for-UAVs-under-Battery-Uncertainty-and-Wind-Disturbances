std_msgs/Header header

# Legacy polar representation. Direction is degrees clockwise from north.
float64 speed
float64 direction
float64 gust_factor

# Preferred PX4/research representation in the horizontal NED plane.
float64 north_mps
float64 east_mps
float64 std_mps
bool vector_valid
string source
