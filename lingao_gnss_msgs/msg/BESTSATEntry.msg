# N4 satellite-system values for BESTSAT (OBSVM tracking status uses a different enum).
uint32 SYSTEM_GPS=0
uint32 SYSTEM_GLONASS=1
uint32 SYSTEM_SBAS=2
uint32 SYSTEM_GALILEO=5
uint32 SYSTEM_BEIDOU=6
uint32 SYSTEM_QZSS=7
uint32 SYSTEM_NAVIC=9

uint32 satellite_system
# Low 16 bits: PRN/slot. High 16 bits: signed GLONASS frequency channel, zero for other systems.
uint32 satellite_id
# Binary GOOD is 0.
uint32 status
# Raw constellation-specific band-use mask. For BeiDou bits 0/1/2 indicate B1/B2/B3,
# and bit 4 indicates a satellite in common view with the base.
uint32 signal_mask
