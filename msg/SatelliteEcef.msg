# topic for receiving satellite's velocity and position data from ephemeris translator

uint64 timestamp		# time since system start (microseconds)

float64 gps_tow			# GPS time-of-week (s) at which p_*/v_* were computed; the sole time basis for doppler inversion, independent of any host clock
uint64 host_epoch_us		# ROS host wall-clock epoch (us) at publish time; NOT named "timestamp" so uxrce_dds_client leaves it untouched, for genuine cross-process latency measurement

float64 tx_drift        # Transmitter clock drift model (s/s)
float64 rx_drift        # Receiver clock drift model (s/s)


# ECEF Position of Satellites (m)
float32[18] p_x
float32[18] p_y
float32[18] p_z

# ECEF Velocity of Satellites (m/s)
float32[18] v_x
float32[18] v_y
float32[18] v_z

uint8 SAT_INFO_MAX_SATELLITES = 18
uint8 count			# Number of satellites visible to the receiver
uint8[18] svid	 		# Space vehicle ID [1..255], see scheme below

# TOPICS satellite_ecef
