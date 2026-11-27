# Vehicle capability used by planning and validation.
# In this project capability is CONFIGURED per scenario (not estimated online).
uint8 SOURCE_CONFIGURED = 0

std_msgs/Header header
uint8 source
float64 mu               # tire-road friction coefficient assumed for planning [-]
float64 max_lat_accel    # derived planning bound [m/s^2]
float64 max_decel        # derived braking bound [m/s^2], positive
