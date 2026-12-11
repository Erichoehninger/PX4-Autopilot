#
# pacote de EkfScore
#

int32  instance_id
int32  leader_id

float32 vel_test
float32 pos_test
float32 hgt_test
float32 hdg_test

float32 pos_var
float32 vel_var

uint32 ekf_flags
uint8 nav_state

uint64 timestamp_utc
uint64 timestamp
