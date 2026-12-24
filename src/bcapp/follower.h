#pragma once

#include <ESP32Servo.h>

namespace bcstem {

template<typename CFG, typename SONAR, typename MOTORSET>
class Follower {

  using C = typename CFG::Follower;

public:

  Follower(SONAR& sonar_, MOTORSET& motors_, Servo& servo_):
    _sonar(sonar_),
    _motors(motors_),
    _servo(servo_)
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

  bool swing() {
    Serial.print("followr search ");
    Serial.print(_currentSearchPosition);

    int n = sqrt(_currentSearchPosition * 2);
    bool swingToLeft = (n%2==0);
    swing(swingToLeft);
    return swingToLeft;
  }

  void loop() {

    bool swingToLeft = false;
    if (_lastSonarResult == SonarBase::Result::OUT_OF_REACH) {
      _currentSearchPosition++;
      swingToLeft = swing();
    } 

    auto sonarResult = _sonar.check(C::mmClose, C::mmFar, C::mmReachLimit);

    if (sonarResult != _lastSonarResult) {

      // swing further before next move
      if (_lastSonarResult == SonarBase::Result::OUT_OF_REACH) {
        swing(swingToLeft);
        swing(swingToLeft);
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
  Speed _speed = 256 * 2 / 8;
  Speed _speedBack = 256 * 2 / 8;

  int _currentSearchPosition = 0;

  SonarBase::Result _lastSonarResult = SonarBase::Result::OUT_OF_REACH;

};

} // namespace bcstem