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

    static bool s_lastSwingToLeft = false;

    auto color = getColorFromCatMode(FOLLOWER);
    auto constexpr ledCount = CFG::LEDS::ledCount;


    auto fnLEDs = [&](bool (fn)(uint8_t)){
      for (uint8_t u=0;u<ledCount;u++) {
        if (fn(u)) {
          *(_pLeds + u) = color;
        } else {
          *(_pLeds + u) = CRGB::Black;
        }
      }
    };

    switch (_lastSonarResult) {
      case SonarBase::Result::OUT_OF_REACH: {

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
          fnLEDs( [](auto u){ return u==6 || u==7; } );
        } else {
          fnLEDs( [](auto u){ return u==0 || u==1; } );
        }

        s_lastSwingToLeft = _swingToLeft;
        break;
      }
      case SonarBase::Result::IN_RANGE: {
        fnLEDs( [](auto u){ return u==3 || u==4; } );
        break;
      }
      case SonarBase::Result::TOO_FAR: {
        fnLEDs( [](auto u){ return u==2 || u==5; } );
        break;
      }
      case SonarBase::Result::TOO_CLOSE: {
        fnLEDs( [](auto u){ return u>=1 && u<=6; } );
        break;
      }
    }
    FastLED.show();
  }

  void loop() {

    if (_lastSonarResult == SonarBase::Result::OUT_OF_REACH) {
      _currentSearchPosition++;
      swing();
    } 

    auto sonarResult = _sonar.check(C::mmClose, C::mmFar, C::mmReachLimit);

    if (sonarResult != _lastSonarResult) {

      // swing further before next move
      if (_lastSonarResult == SonarBase::Result::OUT_OF_REACH) {
        swing(_swingToLeft);
        swing(_swingToLeft);
      }

      if (sonarResult == SonarBase::Result::TOO_CLOSE) {
        Serial.println("Too close");
        _motors.move(_speedBack*-1, _speedBack*-1);
      } else if (sonarResult == SonarBase::Result::IN_RANGE) {
        Serial.println("in range");
        _motors.stop();
      } else if (sonarResult == SonarBase::Result::TOO_FAR) {
        Serial.println("Too far");
        _motors.move(_speed, _speed);
      } else if (sonarResult == SonarBase::Result::OUT_OF_REACH) {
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
  Speed _speed = 256 * 2 / 8;
  Speed _speedBack = 256 * 2 / 8;

  bool _swingToLeft = false;

  int _currentSearchPosition = 0;

  SonarBase::Result _lastSonarResult = SonarBase::Result::OUT_OF_REACH;

};

} // namespace bcstem