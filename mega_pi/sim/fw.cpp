// 펌웨어를 그대로 컴파일 (Arduino IDE처럼 Arduino.h를 먼저)
#include "Arduino.h"
#define cosf sim_cosf
#define sinf sim_sinf
#define sqrtf sim_sqrtf
#include FW_INO
