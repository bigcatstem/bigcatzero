#pragma once

#include <ESP32Servo.h>

namespace bcstem {

template<typename CFG, typename SONAR, typename MOTORSET>
class Follower {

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

  void search() {
    /*
    static s_lastSearchMillis = 0;
    if (millis() - s_lastSearchPosition > )



    _currentSearchPosition

    s_lastSearchMillis = millis();
*/
  }

  void loop() {

    auto sonarResult = _sonar.check(200, 300, 650);

    if (sonarResult != _lastSonarResult) {
      if (sonarResult == SonarBase::Result::TOO_CLOSE) {
        _motors.moveAnalog(_speedBack*-1, _speedBack*-1);
      } else if (sonarResult == SonarBase::Result::IN_RANGE) {
        _motors.moveAnalog(0, 0);
      } else if (sonarResult == SonarBase::Result::TOO_FAR) {
        _motors.moveAnalog(_speed, _speed);
      } else if (sonarResult == SonarBase::Result::OUT_OF_REACH) {
        _motors.moveAnalog(_speed, _speedBack);
      }
      _lastSonarResult = sonarResult;
    }
  }

private:

  SONAR& _sonar;
  MOTORSET& _motors;
  Servo& _servo;  
  Speed _speed = 256 * 3 / 8;
  Speed _speedBack = 256 * 4 / 8;

  int _currentSearchPosition = 0;

  SonarBase::Result _lastSonarResult = SonarBase::Result::OUT_OF_REACH;

};

} // namespace bcstem