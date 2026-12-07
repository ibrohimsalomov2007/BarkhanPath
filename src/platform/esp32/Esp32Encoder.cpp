#if defined(ESP32)
#include "Esp32Encoder.h"

#include <driver/gpio.h>
#include <soc/soc_caps.h>
#if SOC_PCNT_SUPPORTED && ESP_ARDUINO_VERSION_MAJOR >= 3
#include <driver/pulse_cnt.h>
#define BP_HAVE_PCNT 1
#endif

namespace bp {

// index = (previous AB << 2) | current AB ; +1 when A leads B
static const int8_t kQuad[16] = {0, -1, 1, 0, 1, 0, 0, -1, -1, 0, 0, 1, 0, 1, -1, 0};

void ARDUINO_ISR_ATTR Esp32Encoder::isrQuad(void* arg) {
  Esp32Encoder* e = static_cast<Esp32Encoder*>(arg);
  uint8_t cur = (gpio_get_level((gpio_num_t)e->a_) << 1) | gpio_get_level((gpio_num_t)e->b_);
  e->count_ = e->count_ + kQuad[((e->state_ << 2) | cur) & 0x0F];
  e->state_ = cur;
}

void ARDUINO_ISR_ATTR Esp32Encoder::isrSingle(void* arg) {
  Esp32Encoder* e = static_cast<Esp32Encoder*>(arg);
  e->count_ = e->count_ + e->dir_;
}

bool Esp32Encoder::beginPcnt() {
#ifdef BP_HAVE_PCNT
  pcnt_unit_config_t uc = {};
  uc.high_limit = 30000;
  uc.low_limit = -30000;
  uc.flags.accum_count = 1;
  pcnt_unit_handle_t unit = nullptr;
  if (pcnt_new_unit(&uc, &unit) != ESP_OK) return false;  // no free unit
  pcnt_glitch_filter_config_t gf = {};
  gf.max_glitch_ns = 1000;
  pcnt_unit_set_glitch_filter(unit, &gf);
  pcnt_chan_config_t ca = {}, cb = {};
  ca.edge_gpio_num = a_;
  ca.level_gpio_num = b_;
  cb.edge_gpio_num = b_;
  cb.level_gpio_num = a_;
  pcnt_channel_handle_t chA = nullptr, chB = nullptr;
  if (pcnt_new_channel(unit, &ca, &chA) != ESP_OK || pcnt_new_channel(unit, &cb, &chB) != ESP_OK) {
    pcnt_del_unit(unit);
    return false;
  }
  pcnt_channel_set_edge_action(chA, PCNT_CHANNEL_EDGE_ACTION_DECREASE, PCNT_CHANNEL_EDGE_ACTION_INCREASE);
  pcnt_channel_set_level_action(chA, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE);
  pcnt_channel_set_edge_action(chB, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_DECREASE);
  pcnt_channel_set_level_action(chB, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE);
  pcnt_unit_add_watch_point(unit, uc.high_limit);
  pcnt_unit_add_watch_point(unit, uc.low_limit);
  gpio_pullup_en((gpio_num_t)a_);
  gpio_pullup_en((gpio_num_t)b_);
  pcnt_unit_enable(unit);
  pcnt_unit_clear_count(unit);
  pcnt_unit_start(unit);
  unit_ = unit;
  return true;
#else
  return false;
#endif
}

bool Esp32Encoder::begin(int pinA, int pinB) {
  a_ = pinA;
  b_ = pinB;
  if (a_ < 0) {
    Serial.println("[Barkhan's Pathing] Encoder pin A not set");
    return false;
  }
  pinMode(a_, INPUT_PULLUP);
  if (b_ >= 0) {
    pinMode(b_, INPUT_PULLUP);
    if (beginPcnt()) return true;
    state_ = (digitalRead(a_) << 1) | digitalRead(b_);
    attachInterruptArg(digitalPinToInterrupt(a_), isrQuad, this, CHANGE);
    attachInterruptArg(digitalPinToInterrupt(b_), isrQuad, this, CHANGE);
  } else {
    attachInterruptArg(digitalPinToInterrupt(a_), isrSingle, this, CHANGE);
  }
  return true;
}

int32_t Esp32Encoder::ticks() {
#ifdef BP_HAVE_PCNT
  if (unit_) {
    int v = 0;
    pcnt_unit_get_count((pcnt_unit_handle_t)unit_, &v);
    return v;
  }
#endif
  return count_;
}

}  // namespace bp
#endif
