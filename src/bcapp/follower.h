#pragma once

#include <ESP32Servo.h>
//#include <FastLED.h>

namespace bcstem {

template<typename CFG, typename SONAR, typename MOTORSET>
class Follower {

  using C = typename CFG::Follower;

public:

  Follower(SONAR& sonar_, MOTORSET& motors_, Servo& servo_, CRGB* pLeds_):
    _sonar(sonar_),
    _motors(motors_),
    _servo(servo_),
    _pLeds(pLeds_)
  {}

  bool setup() {
    Serial.println("Follower::setup");
    return true;
  }

  void onSwitchCatMode() {
    _switchMillis = millis();
  }

  void swing(bool toLeft_) {
    Speed speedSearch = C::swingSpeed;
    uint16_t interval = C::swingInterval;
    Speed r=speedSearch;
    Speed l=speedSearch;

    if (toLeft_) {
      r = speedSearch * -1;
    } else {
      l = speedSearch * -1;
    }

    _motors.move(l, r);
    delay(interval);    
  }

  void swing() {
    Serial.print("follower search ");
    Serial.println(_currentSearchPosition);

    int n = sqrt(_currentSearchPosition * 2);
    _swingToLeft = (n%2==0);
    swing(_swingToLeft);
  }

  void ledLoop() {

    // delay start
    if (millis()-_switchMillis < C::delayStart) {
      return;
    }

    static bool s_lastSwingToLeft = false;

    auto color = getColorFromCatMode(FOLLOWER);
    constexpr auto ledCount = CFG::LEDS::ledCount;

    switch (_lastSonarResult) {
      case SonarResult::OUT_OF_REACH: {

        // Change direction
        if (_swingToLeft!=s_lastSwingToLeft) {
          for (uint8_t u=0;u<ledCount;u++) {
            if (_swingToLeft) {
              *(_pLeds + u) = color;
              if (u!=0) {
                *(_pLeds + (u-1)) = CRGB::Black;
              }
            } else {
              *(_pLeds + (7-u)) = color;
              if (u!=7) {
                *(_pLeds + (7-u+1)) = CRGB::Black;
              }
            }
            FastLED.show();
            delay(20);
          }
        }

        if (_swingToLeft) {
          fillColor(_pLeds, ledCount, color, [](auto u){ return u==6 || u==7; } );
        } else {
          fillColor(_pLeds, ledCount, color, [](auto u){ return u==0 || u==1; } );
        }

        s_lastSwingToLeft = _swingToLeft;
        break;
      }
      case SonarResult::IN_RANGE: {
        fillColor(_pLeds, ledCount, color, [](auto u){ return u==3 || u==4; } );
        break;
      }
      case SonarResult::TOO_FAR: {
        fillColor(_pLeds, ledCount, color, [](auto u){ return u==2 || u==5; } );
        break;
      }
      case SonarResult::TOO_CLOSE: {
        fillColor(_pLeds, ledCount, color, [](auto u){ return u>=1 && u<=6; } );
        break;
      }
    }
    FastLED.show();
  }

  void loop() {

    // delay start
    if (millis()-_switchMillis < C::delayStart) {
      return;
    }

    constexpr Speed speed = C::speed;
    constexpr Speed speedBack = C::speedBack;
    
    if (_lastSonarResult == SonarResult::OUT_OF_REACH) {
      _currentSearchPosition++;
      swing();
    } 

    auto sonarResult = _sonar.check(C::mmClose, C::mmFar, C::mmReachLimit);

    if (sonarResult != _lastSonarResult) {

      // swing further before next move
      if (_lastSonarResult == SonarResult::OUT_OF_REACH) {
        swing(_swingToLeft);
        swing(_swingToLeft);
      }

      if (sonarResult == SonarResult::TOO_CLOSE) {
        Serial.println("Too close");
        _motors.move(speedBack*-1, speedBack*-1);
      } else if (sonarResult == SonarResult::IN_RANGE) {
        Serial.println("in range");
        _motors.stop();
      } else if (sonarResult == SonarResult::TOO_FAR) {
        Serial.println("Too far");
        _motors.move(speed, speed);
      } else if (sonarResult == SonarResult::OUT_OF_REACH) {
        Serial.println("Out of reach");
        _motors.stop();
        _currentSearchPosition=3;
      }
      _lastSonarResult = sonarResult;
    }

  }

private:

  SONAR& _sonar;
  MOTORSET& _motors;
  Servo& _servo;
  CRGB* _pLeds;

  bool _swingToLeft = false;
  uint32_t _switchMillis;

  int _currentSearchPosition = 0;

  SonarResult _lastSonarResult = SonarResult::OUT_OF_REACH;

};

} // namespace bcstem