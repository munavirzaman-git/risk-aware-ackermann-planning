# Output of the capability estimator, consumed by planning and validation.
std_msgs/Header header
float64 mu_estimate            # tire-road friction estimate [-]
float64 mu_lower_bound         # lower confidence bound used for planning [-]
float64 confidence_level       # level of mu_lower_bound, e.g. 0.95
bool    excitation_sufficient  # false -> recent data was not informative; bound held from prior
float64 max_lat_accel          # derived planning bound [m/s^2]
float64 max_decel              # derived braking bound [m/s^2], positive
