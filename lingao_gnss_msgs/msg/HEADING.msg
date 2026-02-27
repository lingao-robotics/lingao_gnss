# MSG ID: 971 heading information
std_msgs/Header             header
GnssHeader                  gnss_header

# Solution Status
SolutionStatus              sol_status
PositionOrVelocityType      pos_type

# Baseline length (m)
float32                     length

# Heading in degrees [0,360)
float32                     heading

# Pitch in degrees +- 90
float32                     pitch

float32                     reserved

# Orientation Standard Deviations (deg)
float32                     heading_stdev
float32                     pitch_stdev

# Station ids
string                      rover_stn_id

# Satellite Usage
uint8                       num_sv_tracked
uint8                       num_sv_in_sol
uint8                       num_sv_obs
uint8                       num_sv_multi

# Enum for solution source
SolutionSource              sol_source

# Extended Solution Status
BestExtendedSolutionStatus  ext_sol_status

# Signal Masks
uint8                       galileo_beidou_sig_mask
uint8                       gps_glonass_sig_mask




