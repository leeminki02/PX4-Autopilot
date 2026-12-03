# Minimal position/velocity used by the GPS spoofing simulation for the emitter
# (physical) and target (claimed) roles. Deliberately separate from
# VehicleGlobalPosition/VehicleLocalPosition (rather than aliased via TOPICS onto
# them) to avoid growing those messages' already near-limit uORB format definitions.

uint64 timestamp		# time since system start (microseconds)
uint64 timestamp_sample

float64 lat			# Latitude, (degrees)
float64 lon			# Longitude, (degrees)
float32 alt			# Altitude AMSL, (meters)

float32 vx			# North velocity in NED local frame, (m/s)
float32 vy			# East velocity in NED local frame, (m/s)
float32 vz			# Down velocity in NED local frame, (m/s)

# additional data for spoofer simulation
# bitmask 32bit spoofed_mask
uint32 spoofed_mask
# uint mode: none / absolute / relative(ramp)
uint8 mode
# offset[3]: maximum position offset delta, NED local frame (m)
float32 offset_n
float32 offset_e
float32 offset_d
# ramp_progress: progress of the ramp relative to its total duration [0.0, 1.0]
float32 ramp_progress
# ramp_rate: rate of change of the ramp progress (i.e., derivative of ramp_progress), (1/s)
float32 ramp_rate

# TOPICS spoofer_position emitter_position target_position
