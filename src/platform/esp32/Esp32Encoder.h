// Barkhan's Pathing - ESP32 encoder input. Uses the hardware pulse counter
// (PCNT) when the chip has one free (fast pods: thousands of counts per turn),
// otherwise pin-change interrupts. Quadrature (A+B) or single channel (A only).
#pragma once
#if defined(ESP32)
#include <Arduino.h>

#include "../../core/Hal.h"

namespace bp {

class Esp32Encoder : public IEncoder {
 public:
  bool begin(int pinA, int pinB);
  int32_t ticks() override;
  void setDirectionHint(int8_t dir) override { if (dir) dir_ = dir; }
  bool hardware() const { return unit_ != nullptr; }

 private:
  static void ARDUINO_ISR_ATTR isrQuad(void* arg);
  static void ARDUINO_ISR_ATTR isrSingle(void* arg);
  bool beginPcnt();
  volatile int32_t count_ = 0;
  volatile uint8_t state_ = 0;
  volatile int8_t dir_ = 1;
  int a_ = -1, b_ = -1;
  void* unit_ = nullptr;  // pcnt_unit_handle_t
};

}  // namespace bp
#endif
