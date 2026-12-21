#pragma once

#include "../bcstem/mcu.h"

// ESP
#include <esp_wifi.h>
#include <esp_now.h>

// Sensors
#include "../bcstem/util.h"
#include "../bcstem/sonar.h"
#include "../bcstem/motorset.h"

// App
#include "zerocatcommon.h"
#include "randomwalker.h"
#include "remotewalker.h"
#include "follower.h"

//#include <Adafruit_NeoPixel.h>

#define LED_COUNT 1
#define LED_BRIGHTNESS 4

namespace bcstem {

struct CFG : public CommonCFG {

  struct Sonar {
    static constexpr bool enable = true;
    static constexpr int Sensitivity = 1;
    static constexpr int mmLimit = 200;
    //static const int mmFree = 300;
  };

  struct Motor {
    static constexpr int LOGICAL_MAX = 255;
    static constexpr int SCALED_LB   = 40; //150; // Min value for the motor to move 
    static constexpr int SCALED_UB   = 255;
    static constexpr uint32_t PWM_FREQUENCY = 20000;
    static constexpr uint8_t PWM_RESOLUTION = 8;
    static constexpr Speed SMOOTHING_THRESHOLD = 10;
  };

};

class ZeroCat {

  struct PinMap4ESP32S {
    using MCU = ESP32S;

  /*
    GND BLACK
    VCC
    D21 GREY      SDA
    D22 PURPLE    SLC
    D15 BLUE      ECHO
    D2  GREEN     L-IN1
    D4  YELLOW    L-IN2 
    D16 ORANGE    R-IN4
    D17 RED       R-IN3
    D5  BROWN     // Pin 5 is already attached to LEDC
    D18 BLACK     // Pin 18 is already attached to LEDC (channel 0, resolution 10)
    D19 WHITE     TRIG
    D21 GREY      SDA 
    RX0
    TX0
    D22 GREEN (DUPLICTED) SCL
    D23 YELLOW    SERVO
  */

    static const uint8_t FL2 = 2;        // L-IN2 YELLOW  4->2 Green
    static const uint8_t FL1 = 4;        // L-IN1 GREEN   2->15->4 BLUE  
    static const uint8_t MotorL1 = FL1;
    static const uint8_t MotorL2 = FL2;
    //static const int BL1 = 22;       // L-IN3 PURPLE
    //static const int BL2 = 21;       // L-IN4 GREY
    //static const int FR1 = 18;       // R-IN2 BLACK
    //static const int FR2 = 19;       // R-IN1 WHITE
    static const uint8_t BR1 = 16;       // R-IN4 ORANGE
    static const uint8_t BR2 = 17;       // R-IN3 RED
    static const uint8_t MotorR1 = BR1;
    static const uint8_t MotorR2 = BR2;
    static const uint8_t ECHO = 15; // BLUE       //       YELLOW     15->4->15
    static const uint8_t TRIG = 19; // WHITE //23;      //       YELLOW
    static const uint8_t SERVO = 15; //23; // YELLOW //21;     // GREY
    static const uint8_t SDA   = MCU::SDA; // 21;  // GREY 
    static const uint8_t SLC   = MCU::SLC; // 22;  // PURPLE
    static const uint8_t RGB_CATMODE = 23;

    // MAC Address: b0:cb:d8:c6:52:04
  };

  struct PinMap_ESP32S_HW394 {
    using MCU = ESP32S;

  /*
    3V3
    GND BLACK
    D15 BLUE      ECHO
    D2  GREEN     L-IN1
    D4  YELLOW    L-IN2 
    D16 ORANGE    R-IN4
    D17 RED       R-IN3
    D5  BROWN     // Pin 5 is already attached to LEDC
    D18 BLACK     // Pin 18 is already attached to LEDC (channel 0, resolution 10)
    D19 WHITE     TRIG
    D21 GREY      SDA 
    RX0
    TX0
    D22 GREEN (DUPLICTED) SCL
    D23 YELLOW    SERVO
  */

    static const uint8_t MotorL1   = 32;
    static const uint8_t MotorL2   = 33;
    static const uint8_t MotorLPWM = 25;
    static const uint8_t MotorR1   = 12;
    static const uint8_t MotorR2   = 14;
    static const uint8_t MotorRPWM = 27;
    static const uint8_t ECHO = 15; //
    static const uint8_t TRIG = 19; //
    static const uint8_t SERVO = 15; // 23; //
    static const uint8_t SDA   = MCU::SDA; // 21;  // GREY 
    static const uint8_t SLC   = MCU::SLC; // 22;  // PURPLE
    static const uint8_t RGB_CATMODE = 23;
    // MAC Address: 20:50:0d:33:af:c0
    // MAC Address: b0:cb:d8:c6:52:04 broken
    //{0x20, 0x50, 0x0d, 0x33, 0xf3, 0x10}
  };

public:

  using PinMap = PinMap_ESP32S_HW394; //PinMap4ESP32S;
  using MCU = PinMap::MCU;

  //static constexpr const uint8_t espNowAddr[] = {0xB0, 0xCB, 0xD8, 0xC6, 0x52, 0x04};  // ESP32S
  static constexpr const uint8_t espNowTargetAddr[] = {0, 0, 0, 0, 0, 0};

  static constexpr bool needI2C = CFG::Sonar::enable;
  static constexpr bool isEspNowReceiver = true;
  static constexpr bool isEspNowSender = false;

  //using Sonar = SonarT<PinMap::ECHO, PinMap::TRIG>;
  //using Sonar = Sonar6180;
  using Sonar = Sonar53L0<CFG>;
 
  /*
  using MotorSet = MotorSet8833T<
    CFG,
    PinMap::MotorL1, 
    PinMap::MotorL2,
    PinMap::MotorR1, 
    PinMap::MotorR2
  >;
  */

  using MotorSet = MotorSet6612T<
    CFG,
    PinMap::MotorL1,
    PinMap::MotorL2,
    PinMap::MotorLPWM,
    PinMap::MotorR1, 
    PinMap::MotorR2,
    PinMap::MotorRPWM
  >;


  ZeroCat() : 
    _randomWalker(_sonar, _motors, _servo),
    _remoteWalker(_sonar, _motors, _servo),
    _follower(_sonar, _motors, _servo),
    //_rgbCatMode{1, PinMap::RGB_CATMODE, NEO_GRB + NEO_KHZ800},
    _catMode(REMOTE_WALKER_SPEED)
  {
  }

  bool setup() {
    bool rc = true;

    Serial.println("ZeroCat::setup");

    // Sensors
    _servo.attach(PinMap::SERVO);
    _servo.write(90);
    rc &= _motors.setup();
    rc &= _sonar.setup(CFG::Sonar::Sensitivity, CFG::Sonar::mmLimit);
    rc &= _randomWalker.setup();
    rc &= _remoteWalker.setup();
    rc &= _follower.setup();

    FastLED.addLeds<WS2812, PinMap::RGB_CATMODE, GRB>(_leds, LED_COUNT);
    FastLED.setBrightness(LED_BRIGHTNESS);
    FastLED.clear();
    
    //fill_solid(_leds, LED_COUNT, CRGB::Red);
    _leds[0] = CRGB::Red;
    FastLED.show();

    testServo(_servo);
    //g_timerServo.start();
    return rc;
  }

  void ledLoop() {

    static bool s_wasConnected = false;

    if (!_espNowConnected) {
      s_wasConnected = false;
      FastLED.setBrightness(LED_BRIGHTNESS);
      fill_rainbow(_leds, 1, millis() / 10);
      FastLED.show();
      return;
    }

    static uint32_t s_lastMillis = 0;
    if (millis()-s_lastMillis<100) {
      return;
    }
    s_lastMillis = millis();

    if (!s_wasConnected) {
      FastLED.clear();
    }

    s_wasConnected = true;
    CRGB color = getColorFromCatMode(_catMode);

    uint8_t brightness = LED_BRIGHTNESS;
    if (_catMode==REMOTE_WALKER_SPEED) {
      brightness = map(_remoteWalker.getSpeed(), 1, 8, 1, 16);
    }

    FastLED.setBrightness(brightness);
    //for (int i=0; i<LED_COUNT; i++) {
      //if (i==3 || i==4) {
        _leds[0] = color;
      //} else {
      //  _leds[i] = CRGB::Black;
      //}
    //}
    FastLED.show();
  }

  void loop() {
    //Serial.println("zerocat::loop");
    if (millis() - _lastHeartbeatMillis > CFG::HEARTBEAT_INTERVAL * 3) {
      _espNowConnected = false;
    } else {
      _espNowConnected = true;
    }

    _motors.loop();
    ledLoop();

    if (_espNowConnected) {
      switch(_catMode) {
        case REMOTE_WALKER:
          _remoteWalker.loop();
          break;
        case FOLLOWER:
          _follower.loop();
          break;
        case REMOTE_WALKER_SPEED:
          _motors.stop();
          //_remoteWalker.loop();
          break;
        case RANDOM_WALKER:
          _randomWalker.loop();
          break;
      }
    } else {
      _motors.stop();
    }

    //Serial.println("zerocat::loop end");
  }

  void onEspNowSent(const uint8_t * macAddr_, esp_now_send_status_t status) {}

  // Running in ISR context, so keep it short and fast
  void onEspNowReceived(const uint8_t * macAddr_, const uint8_t *incomingData_, int len_) {

    _lastHeartbeatMillis = millis();

    //if (len_!= sizeof(JoystickEvent)) {
    //  Serial.println("onEspNowReceived: Invalid JoystickEvent");
    //}

    //bcstem::JoystickEvent* p = (bcstem::JoystickEvent*)incomingData_;
    //Serial.print("onEspNowReceived ");
    //p->println();
  }

  // callback function that will be executed when data is received
  // Running in main loop context, not in ISR context
  void processEspNowPacket(const uint8_t* espNowReceivedBuffer_, int len_) {

    _espNowConnected = true;

    const EventBase* pEventBase = reinterpret_cast<const EventBase*>(espNowReceivedBuffer_);

    if (pEventBase->type==EVENT_JOYSTICK) {

      const JoystickEvent* pEvent = reinterpret_cast<const JoystickEvent*>(espNowReceivedBuffer_); // -2048 to 2048
      //memcpy(&xy, incomingData, sizeof(xy));

      //Serial.print("processEspNowPacket ");
      //pEvent->println();

      if (_catMode!=pEvent->catMode) {
        // switch mode
        _catMode = pEvent->catMode;

        if (_catMode==RANDOM_WALKER) {
          _randomWalker.normalAction();
        } else {
          _motors.stop();
        }
      }

      if (_catMode==REMOTE_WALKER_SPEED) {
        _remoteWalker.onJoystickSetSpeedEvent(pEvent->x, pEvent->y);
      } else {
        _remoteWalker.onJoystickEvent(pEvent->x, pEvent->y);
      }

    }
  }

private:
  Sonar _sonar;
  MotorSet _motors;
  Servo _servo;

  RandomWalker<CFG, Sonar,MotorSet> _randomWalker;
  RemoteWalker<CFG, Sonar,MotorSet> _remoteWalker;
  Follower<CFG, Sonar,MotorSet> _follower;
  CatMode _catMode; 
  //Adafruit_NeoPixel _rgbCatMode;
  CRGB _leds[LED_COUNT];
  bool _espNowConnected = false;
  volatile uint32_t _lastHeartbeatMillis = 0;

};

} // bcstem