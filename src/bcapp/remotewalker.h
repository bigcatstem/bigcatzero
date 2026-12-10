#pragma once

#include <ESP32Servo.h>

namespace bcstem {

template<typename CFG, typename SONAR, typename MOTORSET>
class RemoteWalker {

public:

  RemoteWalker(SONAR& sonar_, MOTORSET& motors_, Servo& servo_):
    _sonar(sonar_),
    _motors(motors_),
    _servo(servo_)
  {}

  void move() {

    if (_targetLeftSpeed==0 && _targetRightSpeed==0) { 
      _motors.moveAnalog(0, 0);
      return;
    }

    Speed dl = abs(_targetLeftSpeed-_motors.leftSpeed());
    Speed dr = abs(_targetRightSpeed-_motors.rightSpeed());

    Speed l = _targetLeftSpeed;
    if (dl>50) {
      Serial.print("RemoteWalker::move right smoothing: ");
      Serial.print(_targetLeftSpeed);
      Serial.print("->");
      Serial.println((_targetLeftSpeed+_motors.leftSpeed()) / 2);
      l = (_targetLeftSpeed+_motors.leftSpeed()) / 2;
    }
    Speed r = _targetRightSpeed;
    if (dr>50) {
      Serial.print("RemoteWalker::move left smoothing: ");
      Serial.print(_targetRightSpeed);
      Serial.print("->");
      Serial.println((_targetRightSpeed+_motors.rightSpeed()) / 2);
      r = (_targetRightSpeed+_motors.rightSpeed()) / 2;
    }

    _motors.moveAnalog(l, r);
  }

  void move(Speed lSpeed_, Speed rSpeed_) {
    _targetLeftSpeed = lSpeed_;
    _targetRightSpeed = rSpeed_;
    move();
  }

  // -2048->2048
  void onControl(int16_t x_, int16_t y_) {

    Serial.print("onControl ");
    Serial.print(x_);
    Serial.print(",");
    Serial.println(y_);

    if (x_==0 && y_==0) {
      move(0, 0);
      return;
    }

    // Skip the joystick movement if newly blocked
    bool isNewlyBlocked = checkBlockedAndBackward();
    if (isNewlyBlocked) {
      Serial.println("Newly blocked. Skip joystick movement");
      return;
    }

    // -256->256
    int16_t x = x_ / 8;
    int16_t y = y_ / 8;

    float fy = abs(y);
    float fx = abs(x);
    float ft = atan(fy/fx);

    uint8_t q = 0;
    const float pi = 3.14;
    if (x>0 && y>=0) {
      ft = ft;
      q = 1;
    } else if (x<=0 && y>0) {
      ft = pi - ft;
      q = 2;
    } else if (x<0 && y<=0) {
      ft = pi + ft;
      q = 3;
    } else if (x>=0 && y<0) {
      ft = 2*pi - ft;
      q = 4;
    }
    
    int32_t r = sqrt (fx*fx + fy*fy);
    r = r - min(fx,fy) / 2;

    int16_t o = r * cos(2*(ft-3.14/2));

    /*
    Serial.print("onControl ");
    Serial.print(ft*180/3.14);Serial.print(" ");
    Serial.print(r);Serial.print(" ");
    Serial.print(o);Serial.print(" ");
    Serial.println(q);
    */

    if (q==1) {
      move(r, o);
    } else if (q==2) {
      move(o, r);
    } else if (q==3) {
      move(r*-1, o*-1);
    } else if (q==4) {
      move(o*-1, r*-1);
    }

    checkBlockedAndBackward();

  }

  bool setup() {
    Serial.println("RemoteWalker::setup");
    return true;
  }

  bool checkBlockedAndBackward() {
    bool isBlocked = _sonar.isBlocked();
    if (isBlocked) {
      Serial.println("remotewalker blocked");
      _motors.moveAnalog(-75, -75);
    } 

    // unblock
    if (_wasBlocked && !isBlocked) {
      Serial.println("remotewalker unblocked");
      _motors.moveAnalog(0, 0);
      _wasBlocked = false;
    }

    bool isNewlyBlocked = isBlocked && !_wasBlocked;
    _wasBlocked = isBlocked;

    return isNewlyBlocked;
  }

  void loop() {
    checkBlockedAndBackward();


    if (_targetLeftSpeed!=_motors.leftSpeed() || _targetRightSpeed!=_motors.rightSpeed()) {
      Serial.println("RemoteWalker::loop smoothing: ");
      move();
    }
  }

private:

  SONAR& _sonar;
  MOTORSET& _motors;
  Servo& _servo;

  Speed _targetLeftSpeed = 0; // actual speed is _motors.leftSpeed() / righSpeed()
  Speed _targetRightSpeed = 0;

  bool _wasBlocked = false;

};

} // namespace bcstem