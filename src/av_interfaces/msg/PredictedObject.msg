uint8 MODEL_CONSTANT_VELOCITY = 0
uint8 MODEL_CONSTANT_ACCELERATION = 1

uint32 id
uint8 model
float64 length              # oriented-box footprint [m]
float64 width               # [m]
PredictedState[] states     # strictly increasing t, states[0].t = 0
