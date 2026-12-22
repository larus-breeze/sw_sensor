# GNSS driver test data

`x20d_hdg200_pvt-daheading_60s.bin`: 60 s of a u-blox ZED-X20D (HDG 2.00),
NAV-PVT + NAV-DAHEADING at 10 Hz, recorded over USB. The antennas had a poor
sky view, so the heading is invalid in parts of the recording and the receiver
then sends NAV-DAHEADING only once per second (#351).

Format: per message a 4-byte arrival time (µs, little endian), a 2-byte
length, then the complete UBX frame. Latitude, longitude and heights in
NAV-PVT are shifted to a neutral reference point (checksums recomputed).
