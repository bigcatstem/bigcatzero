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

  void move(Speed lSpeed_, Speed rSpeed_) {
    _motors.moveAnalog(lSpeed_, rSpeed_);
  }

  // -2048->2048
  void onJoystickSetSpeedEvent(int16_t x_, int16_t y_) {
    if (x_ >= 2048*9/10 || y_ >= 2048*9/10) {
      _speedFactor += 1;
    }
    if (x_ <= -2048*9/10 || y_ <= -2048*9/10) {
      _speedFactor -= 1;
    }

    if (_speedFactor<1) { _speedFactor = 1; }
    if (_speedFactor>8) { _speedFactor = 8; }
  }

  // -2048->2048
  void onJoystickEvent0(int16_t x_, int16_t y_) {

    Serial.print("onJoystickEvent ");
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
    r = r * _speedFactor / 8;

    int16_t o = r * cos(2*(ft-3.14/2));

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

  // -2048->2048
  void onJoystickEvent(int16_t x_, int16_t y_) {

    Serial.print("onJoystickEvent ");
    Serial.print(x_);
    Serial.print(",");
    Serial.println(y_);

    if (x_==0 && y_==0) {
      move(0, 0);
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
    r = r * _speedFactor / 8;

    int32_t o = r;
    if (x>50 || x<-50) {
      o = r / 3;
      if (abs(x)>abs(y)) {
        o = 0;
      }
    }

    if (q==1) {
      move(r, o);
    } else if (q==2) {
      move(o, r);
    } else if (q==3) {
      move(o*-1, o*-1);
    } else if (q==4) {
      move(o*-1, o*-1);
    }

    //checkBlockedAndBackward();
  }


  bool setup() {
    Serial.println("RemoteWalker::setup");
    return true;
  }

  bool checkBlockedAndBackward() {
    bool isForward = _motors.leftSpeed() > 0 && _motors.rightSpeed() > 0;
    bool isBlocked = isForward && _sonar.isBlocked();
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
    //checkBlockedAndBackward();
  }

  Speed getSpeedFactor() const {
    return _speedFactor;
  }

private:

  SONAR& _sonar;
  MOTORSET& _motors;
  Servo& _servo;

  Speed _speedFactor = 4;

  bool _wasBlocked = false;

};

} // namespace bcstem