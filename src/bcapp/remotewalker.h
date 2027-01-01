#pragma once

#include <ESP32Servo.h>

namespace bcstem {

enum AngleMode : uint8_t {
  Stop = 0,
  Forward,
  Left1,
  Left2,
  Left3,
  Left4,
  Right1,
  Right2,
  Right3,
  Right4,
  Backward
};

template<typename CFG, typename SONAR, typename MOTORSET>
class RemoteWalker {

  using C = typename CFG::RemoteWalker;

public:

  RemoteWalker(SONAR& sonar_, MOTORSET& motors_, Servo& servo_, CRGB* pLeds_):
    _sonar(sonar_),
    _motors(motors_),
    _servo(servo_),
    _pLeds(pLeds_)
  {}

  void moveAngleMode(AngleMode angleMode_, Speed speed_=0, uint16_t angle_=0) {
    _angleMode = angleMode_;

    Speed l = speed_;
    Speed r = speed_;
    constexpr float pi = 3.14;

    switch(angleMode_) {
      case Forward: break;
      case Left1:  {
        r = speed_ * 4 / 3;
        l = r * cos((angle_-10)*pi/180);
        break;
      }
      case Right1: { 
        l = speed_ * 4 / 3;
        r = l * cos((angle_+10)*pi/180);  
        break;
      }
      case Left2:  l = 0;           break;
      case Right2: r = 0;           break;
      case Left3:  l = speed_ * -1; break;
      case Right3: r = speed_ * -1; break;
      case Backward:
        l = speed_ * -1;
        r = speed_ * -1;
        break;
      case Stop:
        l = 0;
        r = 0;
        break;
    }

    move(l, r);
  }

  void move(Speed lSpeed_, Speed rSpeed_) {
    _motors.move(lSpeed_, rSpeed_);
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
    bool isNewlyBlocked = checkBlocked();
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

    //checkBlockedAndBackward();
  }

  // -2048->2048
  void onJoystickEvent(int16_t x_, int16_t y_) {

    Serial.print("onJoystickEvent ");
    Serial.print(x_);
    Serial.print(",");
    Serial.println(y_);

    if (x_==0 && y_==0) {
      moveAngleMode(Stop);
      return;
    }

    if (abs(x_) < C::joystickThreshold && abs(y_) < C::joystickThreshold) {
      moveAngleMode(Stop);
      return;
    }

    constexpr float pi = 3.14;
    // -256->256
    int16_t x = x_ / 8;
    int16_t y = y_ / 8;
    float fy = abs(y);
    float fx = abs(x);
    float ft = 0;
    if (fx!=0) {
      ft = atan(fy/fx);
    } else {
      ft = pi / 2;
    }

    uint16_t deg = ft * 180 / pi;

    uint8_t q = 0;
    if (x>0 && y>=0) {
      q = 1;
    } else if (x<=0 && y>0) {
      deg = 180 - deg;
      q = 2;
    } else if (x<0 && y<=0) {
      deg = 180 + deg;
      q = 3;
    } else if (x>=0 && y<0) {
      deg = 360 - deg;
      q = 4;
    }

    int32_t R = sqrt (fx*fx + fy*fy);

    AngleMode angleMode = Stop;

    // 0 degree is forward.  count clockwise.
    deg = (deg + 270) % 360;
    deg = 360 - deg;
    //Serial.println(deg);

    if (deg >= 360-5 || deg <= 5) {
      angleMode = Forward;

    } else if (deg > 5 && deg < 80) {
      angleMode = Right1;
    } else if (deg < 360-5 && deg > 360-80) {
      angleMode = Left1;

    } else if (deg >= 80 && deg <= 120) {
      angleMode = Right2;
    } else if (deg <= 360-80 && deg >= 360-120) {
      angleMode = Left2;

    } else if (deg > 120 && deg < 160) {
      angleMode = Right3;
    } else if (deg < 360-120 && deg > 360-160) {
      angleMode = Left3;

    } else {
      angleMode = Backward;
    }

  
    if (_lastSonarResult == SonarResult::TOO_CLOSE && angleMode==Forward) {
      ;
    } else {

      if (_lastSonarResult == SonarResult::IN_RANGE && _speedFactor > 3 && angleMode==Forward) {
        // reduce speed
        R = R * (_speedFactor-3) / 8;
      } else {
        R = R * _speedFactor / 8;
      }

      moveAngleMode(angleMode, R, deg);
    } 
    bool b = checkBlocked();

  }

  bool setup() {
    Serial.println("RemoteWalker::setup");
    return true;
  }

  void onSwitchCatMode() {
    moveAngleMode(Stop);
  }

  // isNewlyBlocked
  bool checkBlocked() {

    //bool isBlocked = _sonar.isBlocked();

    _lastSonarResult = _sonar.check(C::mmClose, C::mmFar, C::mmReachLimit);

    if (_lastSonarResult == SonarResult::TOO_CLOSE) {
      if (_angleMode==Forward) {
        moveAngleMode(Stop);
      }
      Serial.println("remotewalker blocked");
    } 

    return true;

  }

  void ledLoop() {

    auto color = getColorFromCatMode(REMOTE_WALKER);
    constexpr auto ledCount = CFG::LEDS::ledCount;

    switch(_lastSonarResult) {
      case SonarResult::TOO_CLOSE:
        fillColor(_pLeds, ledCount, color, [](auto u){ return u>=1 && u<=6; } );
        break;
      case SonarResult::IN_RANGE:
        fillColor(_pLeds, ledCount, color, [](auto u){ return u>=2 && u<=5; } );
        break;
      case SonarResult::TOO_FAR:
      case SonarResult::OUT_OF_REACH:
        fillColor(_pLeds, ledCount, color, [](auto u){ return u==3 || u==4; } );
        break;
   }

   FastLED.show();
  }

  void loop() {
    bool b = checkBlocked();
  }

  Speed getSpeedFactor() const { return _speedFactor; }

  AngleMode getAngleMode() const { return _angleMode; }

private:

  SONAR& _sonar;
  MOTORSET& _motors;
  Servo& _servo;
  CRGB* _pLeds;
  
  Speed _speedFactor = C::speedFactor;
  AngleMode _angleMode = Stop;
  SonarResult _lastSonarResult = SonarResult::OUT_OF_REACH;

};

} // namespace bcstem