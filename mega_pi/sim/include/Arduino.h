// PC 시뮬레이션용 Arduino API (rc_mega.ino가 쓰는 것만)
#pragma once
#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdarg.h>
#include <math.h>
#include <algorithm>

#define HIGH 1
#define LOW 0
#define INPUT 0
#define OUTPUT 1
#define INPUT_PULLUP 2
#define CHANGE 1

uint32_t millis(void);
uint32_t micros(void);
void delay(unsigned long ms);
void delayMicroseconds(unsigned int us);
void pinMode(uint8_t pin, uint8_t mode);
void digitalWrite(uint8_t pin, uint8_t v);
int  digitalRead(uint8_t pin);
int  digitalPinToInterrupt(uint8_t pin);
void attachInterrupt(int irq, void (*fn)(void), int mode);
void noInterrupts(void);
void interrupts(void);

class HardwareSerial {
 public:
  int port;
  explicit HardwareSerial(int p) : port(p) {}
  void begin(unsigned long baud);
  int available(void);
  int read(void);
  size_t write(uint8_t b);
  size_t write(const uint8_t *b, size_t n);
  int availableForWrite(void);
};
extern HardwareSerial Serial, Serial2, Serial3;

// CPU 시간 모델 (AVR 16 MHz 부동소수점)
void sim_cpu(uint32_t us);
static inline float sim_cosf(float x) { sim_cpu(130); return ::cosf(x); }
static inline float sim_sinf(float x) { sim_cpu(130); return ::sinf(x); }
static inline float sim_sqrtf(float x) { sim_cpu(35); return ::sqrtf(x); }
