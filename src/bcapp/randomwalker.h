#pragma once

//#include "motorset.h"
//#include "sonar.h"
#include <ESP32Servo.h>

namespace bcstem {

template<typename CFG, typename SONAR, typename MOTORSET>
class RandomWalker {

  using C = typename CFG::RandomWalker;

enum Action : uint8_t {
  ACTION_FORWARD = 0,
  ACTION_RIGHT,
  ACTION_LEFT,
  ACTION_BACK,
  //ACTION_BACK_SMALL,
  ACTION_STOP,
  ACTION_MAX
};

enum Mode : uint8_t {
  MODE_NORMAL,
  MODE_BLOCKED,
  MODE_BLOCKED_SCAN
};

public:

  RandomWalker(SONAR& sonar_, MOTORSET& motors_, Servo& servo_, CRGB* pLeds_):
    _sonar(sonar_),
    _motors(motors_),
    _servo(servo_),
    _pLeds(pLeds_)
  {}

  bool setup() {
    Serial.println("Walker::setup");
    minSteps[ACTION_FORWARD] = 3000;
    minSteps[ACTION_RIGHT] = 200;
    minSteps[ACTION_LEFT] = 200;
    minSteps[ACTION_BACK] = 200;
    //minSteps[ACTION_BACK_SMALL] = 100;
    minSteps[ACTION_STOP] = 500;
    return true;
  }

  void onSwitchCatMode() {
    _switchModeMillis = millis();
  }

  void action(Action action_, Speed speed_) {
    switch(action_) {
      case ACTION_FORWARD: _motors.forward(speed_); break;
      case ACTION_RIGHT:   _motors.rotateRight(speed_); break;
      case ACTION_LEFT:    _motors.rotateLeft(speed_); break;
      case ACTION_BACK:    _motors.backward(speed_); break;
      //case ACTION_BACK_SMALL:    _motors.backward(); break;
      case ACTION_STOP:    _motors.stop(); break;
      default:             _motors.stop();
    }
    _action = action_;
    _duration = random(minSteps[_action], minSteps[_action]*2);
    _actionStartMs = millis();
  }


  void normalAction() {
    //if (_lastSonarResult==SonarResult::TOO_FAR)  {
    //  action(ACTION_FORWARD, C::speed / 2);
    //} else {
      action(ACTION_FORWARD, C::speed);
    //}

    return;
  }


  // return action
  void blockedScan() {
    _motors.rotate(_rotateToLeft, C::speedRotate);
    delay(C::swingInterval);
  }

  void ledLoop() {

    // delay start
    if (millis()-_switchModeMillis < C::delayStart) {
      return;
    }

    auto color = getColorFromCatMode(RANDOM_WALKER);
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

    // delay start
    if (millis()-_switchModeMillis < C::delayStart) {
      return;
    }

    //Serial.println("Walker::loop");

    //_cnt++;

    //unsigned long dCm = _sonar.ping();
    //Serial.println(dCm);
    //Serial.println(_action);

    auto sonarResult = _sonar.check(C::mmClose, C::mmFar, C::mmReachLimit);
    _lastSonarResult = sonarResult;

    bool newlyBlocked = false;
    bool newlyUnblocked = false;

    if (_mode==MODE_NORMAL && sonarResult==SonarResult::TOO_CLOSE) {
      newlyBlocked = true;
    }

    if (_mode==MODE_BLOCKED && (sonarResult==SonarResult::TOO_FAR || sonarResult==SonarResult::OUT_OF_REACH)) {
      newlyUnblocked = true;
    }

    if (sonarResult==SonarResult::TOO_FAR || sonarResult==SonarResult::OUT_OF_REACH) {
      _mode = MODE_NORMAL;
    }

    if (sonarResult==SonarResult::TOO_CLOSE) {
      _mode = MODE_BLOCKED;
    }

    if (newlyUnblocked) {
      action(ACTION_STOP, 0);
      delay(250);
      return;
    }

    if (_mode==MODE_NORMAL) {
      normalAction();
      return;
    }

    if (newlyBlocked) {
      action(ACTION_STOP, 0);
      action(ACTION_BACK, C::speedBack);
      _rotateToLeft = (rand()%2==0);
      _blockedStartMs = millis();
      return;
    }

    if (_mode==MODE_BLOCKED) {
      if (millis() - _blockedStartMs < 100 && _blockedStartMs!=0) {
        action(ACTION_BACK, C::speedBack);
        return;
      }
      if (millis() - _blockedStartMs < 200 && _blockedStartMs!=0) {
        action(ACTION_STOP, 0);
        return;
      }

      if (millis() - _blockedStartMs > 10000 && _blockedStartMs!=0) {
        return;
      }
      blockedScan();
    }

  }

private:

  SONAR& _sonar;
  MOTORSET& _motors;
  Servo& _servo;
  CRGB* _pLeds;

  uint32_t _switchModeMillis;

  unsigned long _actionStartMs = 0;
  unsigned long _blockedStartMs = 0;
  int _action = ACTION_STOP;
  int _mode = MODE_NORMAL;
  int _duration = 0;
  bool _rotateToLeft = false;
  int minSteps[ACTION_MAX];

  SonarResult _lastSonarResult = SonarResult::OUT_OF_REACH;

};

} // namespace bcstem
