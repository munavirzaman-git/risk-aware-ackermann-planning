# Predicted state of an obstacle's footprint centre at time t.
float64 t                       # time since PredictedObjects.header.stamp [s]
float64 x                       # mean position [m]
float64 y
float64 yaw                     # [rad]
float64 vx                      # [m/s], frame of the header
float64 vy
float64[3] position_covariance  # [xx, xy, yy] [m^2]
