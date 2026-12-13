// PC 시뮬레이션용: Arduino.h 대신 이 폴더의 흉내 헤더를 쓴다
#pragma once
#include <stdint.h>
#define WIRE_HAS_TIMEOUT 1
class TwoWire {
 public:
  void begin(void);
  void setClock(uint32_t hz);
  void setWireTimeout(uint32_t us, bool reset);
  void beginTransmission(uint8_t addr);
  size_t write(uint8_t b);
  uint8_t endTransmission(void);
  uint8_t endTransmission(uint8_t sendStop);   // false: STOP 없이 이어서 읽기 (반복 시작)
  uint8_t requestFrom(uint8_t addr, uint8_t len);
  int read(void);
};
extern TwoWire Wire;
