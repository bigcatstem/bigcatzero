#pragma once

#include "FastLED.h"

namespace bcstem {

struct CommonCFG {
  static constexpr uint32_t HEARTBEAT_INTERVAL = 500;
};

enum CatMode : uint8_t {
  RANDOM_WALKER = 0,
  REMOTE_WALKER_SPEED,
  REMOTE_WALKER,
  FOLLOWER,
  CAT_MODE_MAX
};

CRGB getColorFromCatMode(CatMode catMode_) {
  switch(catMode_) {
    case RANDOM_WALKER:
      return CRGB::Blue;
    case REMOTE_WALKER:
      return CRGB::Yellow;
    case REMOTE_WALKER_SPEED:
      return CRGB::White;
    case FOLLOWER:
      return CRGB::Green;
    default:
      return CRGB::Black;
  }

}

enum EventType : uint8_t {
  EVENT_HEARTBEAT = 0,
  EVENT_JOYSTICK = 1,
};

struct EventBase {
  public:
  uint16_t magic = 0xABCD;
  uint16_t seq = 0;
  uint8_t type = 0;

  EventBase(uint8_t type_) : type{type_} {}

};

struct HeartbeatEvent : public EventBase {

  HeartbeatEvent(uint16_t seq_) : EventBase{EVENT_HEARTBEAT} 
  {
    seq = seq_;
  }

};

struct JoystickEvent : public EventBase {
  int16_t x;
  int16_t y;
  CatMode catMode;

  JoystickEvent(int16_t x_, int16_t y_, CatMode catMode_) : EventBase{EVENT_JOYSTICK}, x(x_), y(y_), catMode(catMode_) {}

  void print() const {
    Serial.print("JoystickEvent ");
    Serial.print(seq);Serial.print(" ");
    Serial.print(x);Serial.print(",");
    Serial.print(y);Serial.print(" catMode:");
    Serial.print(catMode);
  }

  void println() const {
    Serial.print("JoystickEvent ");
    Serial.print(seq);Serial.print(" ");
    Serial.print(x);Serial.print(",");
    Serial.print(y);Serial.print(" catMode:");
    Serial.println(catMode);
  }

};

}