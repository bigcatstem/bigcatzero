
#pragma once

#include "../bcstem/mcu.h"
#include "../bcstem/util.h"

#include "zerocatcommon.h"

#include <ezButton.h>
#include <fastled.h>

// Range: -2048 to 2048
// Setup: get center and tolerance
// Noise filtering
// - Special case for center: if pos - center < tolerance => active keep center
// - Last - Center < tolerance => filter out

// TODO: Button for center setting

namespace bcstem {

struct CFG : public CommonCFG {

  static constexpr uint8_t toleranceFactor = 1; 

  /*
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
  */

};

class ZeroRemote {

  struct PinMap4ESP32S3 {
    using MCU = ESP32S3;
    static const uint8_t VRX = 4; //
    static const uint8_t VRY = 5; //
    static const uint8_t SW  = 6; //
    static const uint8_t SDA = MCU::SDA; // 8
    static const uint8_t SLC = MCU::SLC; // 9
  };

  struct PinMap4ESP32C3 {
    using MCU = ESP32C3;
    static const uint8_t VRX = 3; //
    static const uint8_t VRY = 4; //
    static const uint8_t SW  = 2; //
    static const uint8_t SDA = MCU::SDA; // -1
    static const uint8_t SLC = MCU::SLC; // -1

    static const uint8_t LED_B = 9; //
    static const uint8_t LED_G = 20; //
    static const uint8_t LED_R = 10; //

    static const uint8_t LED_RGB = 21; //0; //

  };


public:

  //using PinMap = PinMap4ESP32S3;
  using PinMap = PinMap4ESP32C3;

  ZeroRemote() : _button(PinMap::SW) {}

  static constexpr const uint8_t espNowAddr[] = {0x70, 0xAF, 0x09, 0x0D, 0x35, 0x14};  // ESP32C3 super mini
  //static constexpr const uint8_t espNowTargetAddr[] = {0xB0, 0xCB, 0xD8, 0xC6, 0x52, 0x04}; // ESP32S
  //static constexpr const uint8_t espNowTargetAddr[] = {0x20, 0x50, 0x0d, 0x33, 0xf3, 0x10}; // ESP32S HW394 broken
  //static constexpr const uint8_t espNowTargetAddr[] = {0x4C, 0xC3, 0x82, 0xF2, 0xBC, 0x3C}; // ESP32S HW394 broken
  static constexpr const uint8_t espNowTargetAddr[] = {0x20, 0x50, 0x0d, 0x33, 0xaf, 0xc0}; // ESP32S HW394 

  static constexpr bool needI2C = false;
  static constexpr bool isEspNowReceiver = false;
  static constexpr bool isEspNowSender = true;

  void setCenter() {
    Stat xData;
    Stat yData;
    // mid point

    constexpr int SAMPLE_SIZE = 1000;
    for (int i=0;i<SAMPLE_SIZE;i++) {
      delay(1);
      xData.sample(getX());
      yData.sample(getY());
    }
    _xCenter = xData.average();
    _yCenter = yData.average();
    _xTolerance = xData.derivation() * CFG::toleranceFactor;
    _yTolerance = yData.derivation() * CFG::toleranceFactor;

    Serial.print("Center:");
    Serial.print(_xCenter);
    Serial.print(",");
    Serial.print(_yCenter);
    Serial.print(" Tolerance:");
    Serial.print(_xTolerance);
    Serial.print(",");
    Serial.println(_yTolerance);

    _lastXY.x = 0;
    _lastXY.y = 0;

    sendCenter();
  }

  bool setup() {
    bool rc = true;
    Serial.println("ZeroRemote::setup()");

    FastLED.addLeds<WS2812, PinMap::LED_RGB, GRB>(_leds, 1);
    FastLED.setBrightness(5);
    FastLED.clear();
    _leds[0] = CRGB::Red;
    FastLED.setBrightness(4);
    FastLED.show();

    constexpr uint32_t f = 5000;
    constexpr uint8_t res = 8;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    constexpr uint8_t pins[] = {PinMap::LED_R, PinMap::LED_G, PinMap::LED_B};
    for (auto pin: pins) {
      rc &= ledcAttach(pin, f, res);
    }
#else
    analogWriteFrequency(f);
    analogWriteResolution(res);
#endif

    analogWrite(PinMap::LED_R, 127);
    analogWrite(PinMap::LED_G, 127);
    analogWrite(PinMap::LED_B, 127);

    setCenter();
    return rc;
  }

  void sendCenter() {
    sendJoystickEvent(0, 0);
    _lastAtCenter = true;
  }

  template<typename EVENT>
  bool sendEvent(const EVENT e_) {
    // Send message via ESP-NOW
    esp_err_t result = esp_now_send(espNowTargetAddr, (uint8_t *) &e_, sizeof(e_));
    
    if (result != ESP_OK) {
      Serial.print("Error sending the data. esp_now_send return ");
      Serial.println(result);
      return false;
    }
    return true;
  }

  void sendJoystickEvent(int16_t x_, int16_t y_) {
    JoystickEvent e {x_, y_, _catMode};
    e.seq = _espNowSeq++;

    // Send message via ESP-NOW
    /*
    esp_err_t result = esp_now_send(espNowTargetAddr, (uint8_t *) &e, sizeof(e));
    
    if (result == ESP_OK) {
      e.print();
      Serial.println(" Sent with success");
    } else {
      Serial.print("Error sending the data. esp_now_send return ");
      Serial.println(result);
    }
    */

    if (_catMode==REMOTE_WALKER_SPEED) 
    {
      static uint32_t s_last = 0;
      if (millis() - s_last < 100) { return; }
      s_last = millis();
    }

    if (sendEvent(e)) {
      e.println();
      _lastXY.x = x_;
      _lastXY.y = y_;
    }

  }

  static constexpr int16_t ANALOG_MAX = 4096;

  int16_t getX() {
    return ANALOG_MAX - analogRead(PinMap::VRX);
  }

  int16_t getY() {
    return ANALOG_MAX - analogRead(PinMap::VRY);
  }
 
  //
  XY16 getXYFromJoystick() {
    Stat xs;
    Stat ys;

    constexpr int SAMPLE_SIZE = 10;
    for  (int i=0;i<SAMPLE_SIZE;i++) {

      int16_t x0 = getX();
      int16_t y0 = getY();
      int16_t x;
      int16_t y;
      if (x0 > _xCenter) {
        x = map(x0, _xCenter, 4095, 0, 2048);
      } else {
        x = map(x0, _xCenter, 0, 0, -2048);
      }

      if (y0 > _yCenter) {
        y = map(y0, _yCenter, 4095, 0, 2048);
      } else {
        y = map(y0, _yCenter, 0, 0, -2048);
      }

      //Serial.print(x0);
      //Serial.print(",");
      //Serial.println(y0);
      //return XY16 {x, y} ;
      xs.sample(x);
      ys.sample(y);
    }

    return XY16 {xs.averageExclusive(), ys.averageExclusive()} ;
  }

  bool isButtonNewlyPushed(bool& _wasButtonPushed) {
    bool isPushed = _button.isPressed();
    bool yn = false;
    if (!_wasButtonPushed && isPushed) {
      yn = true;
    }
    _wasButtonPushed = isPushed;
    return yn;
  }


  void ledLoop(uint8_t r, uint8_t g, uint8_t b) {

    if (!_espNowConnected) {
      //FastLED.setBrightness(4);
      if (r==0 && g==0 && b==0) {
        fill_rainbow(_leds, 1, millis() / 20);
      } else {
        _leds[0] = CRGB{r, g, b};
      }
      FastLED.show();
      return;
    }

    CRGB color = getColorFromCatMode(_catMode);
    FastLED.setBrightness(4);
    fill_solid(_leds, 1, color);
    FastLED.show();

  }

  void loop() {

    static uint32_t s_lastSendTime = 0;

    _button.loop();

    heartbeating();

    XY16 xy = getXYFromJoystick();

    if (isButtonNewlyPushed(_wasButtonPushed)) {

      Serial.println("Button pushed, change mode");
      _catMode = static_cast<CatMode>((_catMode + 1) % CatMode::CAT_MODE_MAX);
      //if (_catMode==CatMode::RANDOM_WALKER) {
      //  _catMode = static_cast<CatMode>(_catMode + 1);
      //}

      sendJoystickEvent(_lastXY.x, _lastXY.y);
    }

    int16_t x = xy.x;
    int16_t y = xy.y;

    int16_t ax = abs(x);
    int16_t ay = abs(y);

    // Jump to Remote walker
    if (_catMode==RANDOM_WALKER || _catMode==FOLLOWER) {
      if (ax > 2000 || ay > 2000) {
        _catMode = REMOTE_WALKER;
        sendJoystickEvent(_lastXY.x, _lastXY.y);
        return;
      }
    }
    

    float pi = 3.14;
    float a = atan(ay/ax);
    if (x>=0 && y>=0) {
      a = a;
    }  else if (x<0 && y>=0) {
      a = a + pi/2;
    }  else if (x<0 && y<0) {
      a = a + pi;
    }  else  {
      a = a + pi*3/2;
    }
    int l = sqrt( x*x/64 + y*y/64 );
    l = l * 0.4 / 2;
    int r = (l) * (sin(a)       +1)   ;
    int g = (l) * (sin(a+pi*2/3)+1) ;
    int b = (l) * (sin(a+pi*4/3)+1) ;
    analogWrite(PinMap::LED_R, r);
    analogWrite(PinMap::LED_G, g);
    analogWrite(PinMap::LED_B, b);

    ledLoop(r, g, b);

    //Serial.print(r);
    //Serial.print(" , ");
    //Serial.println(g);
    //Serial.print(" , ");
    //Serial.println(b);

    // Special case for center
    if (ax < _xTolerance && ay < _yTolerance) {
      if (!_lastAtCenter || millis()-s_lastSendTime > 200 || s_lastSendTime==0) {
        sendCenter();
        s_lastSendTime = millis();
      }
      //delay(5);
      return;
    }

    if (delta(_lastXY.x, x) < _xTolerance && delta(_lastXY.y, y) < _yTolerance ) {
      static uint16_t s_lastCounter = 0;
      //Serial.print("."); // Filter out noise
      if (s_lastCounter++ > 1000) {
        s_lastCounter = 0;
      } else {
        return;
      }
    }

    sendJoystickEvent(x, y);
    _lastAtCenter = false;
    _lastXY.x = x;
    _lastXY.y = y;

    //delay(100);
  }

  void heartbeating() {
    uint32_t now = millis();
    if (now - _lastHeartbeatMillis < CFG::HEARTBEAT_INTERVAL) {
      return;
    }
    _lastHeartbeatMillis = millis();
    HeartbeatEvent hb{_espNowSeq++};
    if (sendEvent(hb)) {
      ;
    } else {
      Serial.println("Heartbeat send failed");
    }
  }

  void processEspNowPacket(const uint8_t *espNowReceivedBuffer_, int len_) {
  }

  void onEspNowReceived(const uint8_t * macAddr_, const uint8_t *incomingData, int len) {}

  // callback when data is sent
  void onEspNowSent(const uint8_t * macAddr_, esp_now_send_status_t status) {
    if (status == ESP_NOW_SEND_SUCCESS) {
      _espNowConnected = true;
      //Serial.println("Delivery Success");
    } else {
      _espNowConnected = false;
      Serial.print("Last Packet Send Status:");
      Serial.print(status);
      Serial.println(" Delivery Fail");
    }
    //Serial.print("\r\nLast Packet Send Status:");
    //Serial.print(status);
    //Serial.println(status == ESP_NOW_SEND_SUCCESS ? " Delivery Success" : " Delivery Fail");

  }

private:

  CRGB _leds[1];
  ezButton _button;
  XY16 _lastXY;
  bool _lastAtCenter = true;
  int16_t _xCenter;
  int16_t _yCenter;
  int16_t _xTolerance;
  int16_t _yTolerance;
  bool _wasButtonPushed = false;
  CatMode _catMode = REMOTE_WALKER_SPEED;
  uint16_t _espNowSeq = 0;
  uint32_t _lastHeartbeatMillis = 0;
  bool _espNowConnected = false;
};

} // bcstem