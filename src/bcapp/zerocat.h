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

#define LED_BRIGHTNESS 3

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
    static constexpr Speed SMOOTHING_THRESHOLD = 50;
  };

  struct LEDS {
    static constexpr uint8_t ledCount = 8;
  };

  struct RandomWalker {
    static constexpr uint16_t mmClose      = 300;
    static constexpr uint16_t mmFar        = 500;
    static constexpr uint16_t mmReachLimit = 600;
    static constexpr Speed speed = 256 * 4 / 8;
    static constexpr Speed speedBack = 256 * 2 / 8;
    static constexpr Speed speedRotate = 256 * 3 / 8;
    static constexpr int swingInterval = 50;
    static constexpr uint32_t delayStart = 1500;

  };

  struct RemoteWalker {
    static constexpr uint16_t mmClose      = 300;
    static constexpr uint16_t mmFar        = 500;
    static constexpr uint16_t mmReachLimit = 600;
    static constexpr uint8_t speedFactor = 5;
    static constexpr uint16_t joystickThreshold = 100;
  };

  struct Follower {
    static constexpr uint16_t mmClose      = 200;
    static constexpr uint16_t mmFar        = 300;
    static constexpr uint16_t mmReachLimit = 600;
    static constexpr Speed speed = 256 * 2 / 8;
    static constexpr Speed speedBack = 256 * 2 / 8;
    static constexpr Speed speedRotate = 256 * 5 / 16;
    static constexpr int swingInterval = 50;
    static constexpr uint32_t delayStart = 1500;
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
    _randomWalker(_sonar, _motors, _servo, _leds),
    _remoteWalker(_sonar, _motors, _servo, _leds),
    _follower(_sonar, _motors, _servo, _leds),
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

    FastLED.addLeds<WS2812, PinMap::RGB_CATMODE, GRB>(_leds, CFG::LEDS::ledCount);
    FastLED.setBrightness(LED_BRIGHTNESS);
    FastLED.clear();
    
    _leds[0] = CRGB::Red;
    FastLED.show();

    testServo(_servo);
    //g_timerServo.start();

    _lastHeartbeatMillis = 0;
    return rc;
  }

  void ledLoop() {
    static bool s_wasConnected = false;
    static uint32_t s_lastMillis = 0;
    static CatMode s_lastCatMode = CatMode::CAT_MODE_MAX;

    constexpr uint8_t ledCount = CFG::LEDS::ledCount;

    uint8_t brightness = LED_BRIGHTNESS;

    if (!_espNowConnected) {
      s_wasConnected = false;
      FastLED.setBrightness(LED_BRIGHTNESS);
      fill_rainbow(_leds, ledCount, millis() / 20);
      FastLED.show();
      return;
    }

    // connected

    if (millis()-s_lastMillis<100) {
      return;
    }
    s_lastMillis = millis();

    if (!s_wasConnected) {
      FastLED.clear();
    }

    s_wasConnected = true;
    CRGB color = getColorFromCatMode(_catMode);

    FastLED.setBrightness(brightness);

    if (_catMode==REMOTE_WALKER_SPEED) {
      //brightness = map(_remoteWalker.getSpeedFactor(), 2, 8, 1, 16);
    
      uint8_t sf = _remoteWalker.getSpeedFactor();
      if (sf==8) {
        color = CRGB::Red;
      }

      for (uint8_t i=0;i<sf;i++) {
        _leds[i] = color;
      }
      for (uint8_t i=sf;i<ledCount;i++) {
        _leds[i] = CRGB::Black;
      }
      FastLED.show();
      return;
    }

    int delay1 = 50;

    if (_catMode != s_lastCatMode) {

      s_lastCatMode = _catMode;
      FastLED.clear();

      for (int u=0;u<=3;u++) {
        if (u!=0) {
          _leds[3-u+1] = CRGB::Black; 
          _leds[4+u-1] = CRGB::Black;
        }
        _leds[3-u] = color;       
        _leds[4+u] = color;
        FastLED.show();
        delay(delay1);
      }

      for (int u=1;u<=3;u++) {
        if (u!=0) {
          _leds[u-1] = CRGB::Black; 
          _leds[7-u+1] = CRGB::Black;
        }
        _leds[u] = color;       
        _leds[7-u] = color;
        FastLED.show();
        if (u!=3) {
          delay(delay1);
        }
      }
    }

    switch (_catMode) {
      case FOLLOWER:
        _follower.ledLoop();
        break;
      case REMOTE_WALKER:
        _remoteWalker.ledLoop();
        break;
      case RANDOM_WALKER:
        _randomWalker.ledLoop();
        break;
    }

  }

  bool checkHeartbeat() {
    uint32_t d = millis() - _lastHeartbeatMillis;
    if (d > CFG::HEARTBEAT_INTERVAL * 4 || _lastHeartbeatMillis==0) {
      _espNowConnected = false;
    } else {
      _espNowConnected = true;
    }

    return _espNowConnected;
  }

  void loop() {
    //Serial.println("zerocat::loop");

    if (!checkHeartbeat()) {
      ;
      //_motors.stop();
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

    if (len_ >= sizeof(EventBase)) {
      const EventBase* pBaseEvent = reinterpret_cast<const EventBase*>(espNowReceivedBuffer_);
      if (pBaseEvent->type==EVENT_HEARTBEAT) {
        _lastHeartbeatMillis = millis();
        _espNowConnected = true;
      }

      if (pBaseEvent->type==EVENT_JOYSTICK && len_ >= sizeof(JoystickEvent)) {
        const JoystickEvent* pEvent = reinterpret_cast<const JoystickEvent*>(espNowReceivedBuffer_); // -2048 to 2048
        //memcpy(&xy, incomingData, sizeof(xy));

        //Serial.print("processEspNowPacket ");
        //pEvent->println();

        if (_catMode!=pEvent->catMode) {
          // switch mode
          _catMode = pEvent->catMode;

          switch(_catMode) {
            case RANDOM_WALKER:
              _randomWalker.onSwitchCatMode();
              //_randomWalker.normalAction();
              break;
            case FOLLOWER:
              _follower.onSwitchCatMode();
              break;
            case REMOTE_WALKER:
              _remoteWalker.onSwitchCatMode();
              break;
          }
        }

        switch(_catMode) {
          case RANDOM_WALKER:
          case REMOTE_WALKER:
            _remoteWalker.onJoystickEvent(pEvent->x, pEvent->y);
          break;

          case REMOTE_WALKER_SPEED:
            _remoteWalker.onJoystickSetSpeedEvent(pEvent->x, pEvent->y);
          break;

          case FOLLOWER:
          break;
        }
      }
    }
  }

private:
  Sonar _sonar;
  MotorSet _motors;
  Servo _servo;

  RandomWalker<CFG,Sonar,MotorSet> _randomWalker;
  RemoteWalker<CFG,Sonar,MotorSet> _remoteWalker;
  Follower<CFG,Sonar,MotorSet> _follower;
  CatMode _catMode; 
  CRGB _leds[CFG::LEDS::ledCount];
  bool _espNowConnected = false;
  volatile uint32_t _lastHeartbeatMillis = 0;

};

} // bcstem