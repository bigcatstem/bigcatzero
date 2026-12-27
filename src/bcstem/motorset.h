#pragma once

// Set MIN_OUTPUT, so that the motor is more responsive to INPUT.  Dead-zone

namespace bcstem {

template<typename CFG>
class MotorSetBase {

protected:

using MCFG = typename CFG::Motor;
using ScaledSpeedMapper = ScaledSpeedMapperT<MCFG::LOGICAL_MAX, MCFG::SCALED_LB, MCFG::SCALED_UB>;

enum Dir : int8_t {
  FRONT = 1,
  BACK = -1,
  STOP = 0
};

  public:
  MotorSetBase() : _defaultSpeed(ScaledSpeedMapper::mid()) {}

  void setSpeed(Speed speed_) {
    _defaultSpeed = ScaledSpeedMapper::map(speed_);
  }

  Speed leftSpeed() { return _leftSpeed; }
  Speed rightSpeed() { return _rightSpeed; }

  protected:
  Speed _defaultSpeed;
  Speed _leftSpeed;
  Speed _rightSpeed;
  Speed _targetLeftSpeed;
  Speed _targetRightSpeed;

};

template<typename CFG, PIN L1, PIN L2, PIN LPWM, PIN R1, PIN R2, PIN RPWM>
class MotorSet6612T : public MotorSetBase<CFG> {
using MCFG = typename CFG::Motor;
using MotorSetBase<CFG>::_defaultSpeed;
using MotorSetBase<CFG>::_leftSpeed;
using MotorSetBase<CFG>::_rightSpeed;
using MotorSetBase<CFG>::_targetLeftSpeed;
using MotorSetBase<CFG>::_targetRightSpeed;
using ScaledSpeedMapper = typename MotorSetBase<CFG>::ScaledSpeedMapper;

public:
  using MotorSetBase<CFG>::setSpeed;

  bool setup() {

    bool rc = true;
    Serial.print("MotorSet6612T::setup ");
    Serial.print("LPWM=");
    Serial.print(LPWM);
    Serial.print(" L1=");
    Serial.print(L1);
    Serial.print(" L2=");
    Serial.print(L2);
    Serial.print(" RPWM=");
    Serial.print(RPWM);
    Serial.print(" R1=");
    Serial.print(R1);
    Serial.print(" R2=");
    Serial.println(R2);

    constexpr PIN pins[] = {LPWM, RPWM};

    if (!setupPWM(pins, MCFG::PWM_FREQUENCY, MCFG::PWM_RESOLUTION)) {
      rc = false;
      GlobalObject::get().errorLog += "setupPWM\n";
      Serial.println("MotorSet6612T::setup setupPWM failed");
    } else {
      Serial.println("MotorSet6612T::setup setupPWM passed");
    }

    pinMode(L1, OUTPUT);
    pinMode(L2, OUTPUT);
    pinMode(R1, OUTPUT);
    pinMode(R2, OUTPUT);

    _defaultSpeed = 128;//ScaledSpeedMapper::mid();
    stop();
    return rc;
  }

  void loop() {
    if (_targetLeftSpeed==_leftSpeed && _targetRightSpeed==_rightSpeed) {
      return;
    }

    moveAnalogSmooth();
  }


  void stop() {
    if (_leftSpeed==0 && 
        _rightSpeed==0 && 
        _targetLeftSpeed==0 && 
        _targetRightSpeed==0)
    {
      return;
    }

    _targetLeftSpeed = 0;
    _targetRightSpeed = 0;

    moveAnalogLeft(0);
    moveAnalogRight(0);
  }

  void rotate(bool toLeft_, Speed speed_) {

    Speed r=speed_;
    Speed l=speed_;

    if (toLeft_) {
      l *= -1;
    } else {
      r *= -1;
    }

    move(l, r);
  }

  void move(Speed lSpeed_, Speed rSpeed_) {
    _targetLeftSpeed = lSpeed_;
    _targetRightSpeed = rSpeed_;
    moveAnalogSmooth();
  }

  // l/r: -255 to 255
  // Smoothing: if the change is too big, then slow down the change
  void moveAnalogSmooth() {

    Speed dl = abs(_targetLeftSpeed-_leftSpeed);
    Speed dr = abs(_targetRightSpeed-_rightSpeed);
    Speed l = _targetLeftSpeed;
    Speed r = _targetRightSpeed;
    bool protection = (isOpposite(_targetLeftSpeed, _leftSpeed) ||
        isOpposite(_targetRightSpeed, _rightSpeed)) && (dl>255 || dr > 255);

    if (protection) 
    {
      l = 0;
      r = 0;
      Serial.print("MotorSet6612T::move protection: ");
      Serial.print(_targetLeftSpeed);
      Serial.print(",");
      Serial.println(_targetRightSpeed);
    } else {
      if (dl > MCFG::SMOOTHING_THRESHOLD) {
        l = (_targetLeftSpeed+_leftSpeed) / 2;
      }
      if (dr > MCFG::SMOOTHING_THRESHOLD) { 
        r = (_targetRightSpeed+_rightSpeed) / 2;
      }
    }

    moveAnalogLeft(l);
    moveAnalogRight(r);

    if (protection) {
      delay(1000);
    }
  }

  void forward(Speed speed_)     { move(speed_,    speed_); }
  void backward(Speed speed_)    { move(speed_*-1, speed_*-1); }
  void rotateLeft(Speed speed_)  { move(speed_*-1, speed_); }
  void rotateRight(Speed speed_) { move(speed_,    speed_*-1); }

protected:
  void moveAnalogLeft(Speed speed_) {
    moveAnalogSingle(L1, L2, LPWM, speed_);
    _leftSpeed = speed_;
  }

  void moveAnalogRight(Speed speed_) {
    moveAnalogSingle(R1, R2, RPWM, speed_);
    _rightSpeed = speed_;
  }

  // level: -255 to 255
  // Out be too small
  // IN          OUT
  // [0,MAX]     [MIN,MAX]
  // [0,-MAX]    [-MIN,-MAX]
  void moveAnalogSingle(PIN in1_, PIN in2_, PIN pwm_, Speed speed_) {
    ScaledSpeed scaled = ScaledSpeedMapper::map(speed_);

    Serial.print("moveAnalogSingle ");
    Serial.print(speed_);
    Serial.print("->");
    Serial.print(scaled);

    if (scaled > 0 ) {
      digitalWrite(in1_, HIGH);
      digitalWrite(in2_, LOW);
      analogWrite(pwm_, scaled);
      Serial.println(" Forward");
    } else if (scaled < 0 ) {
      digitalWrite(in1_, LOW);
      digitalWrite(in2_, HIGH);
      analogWrite(pwm_, scaled * -1);
      Serial.println(" Backward");
    } else {
      digitalWrite(in1_, LOW);
      digitalWrite(in2_, LOW);
      analogWrite(pwm_, 0);
      Serial.println(" Stop");
    }
  }

  
};


template<typename CFG, int FL1, int FL2, int FR1, int FR2>
class MotorSet8833T : public MotorSetBase<CFG> {

using MCFG = typename CFG::Motor;
using MotorSetBase<CFG>::_defaultSpeed;
using ScaledSpeedMapper = typename MotorSetBase<CFG>::ScaledSpeedMapper;

enum Dir : int8_t {
  FRONT = 1,
  BACK = -1,
  STOP = 0
};

public:
  using MotorSetBase<CFG>::setSpeed;

  bool setup() {
    bool rc = true;
    Serial.println("MotorSet8833T::setup");

    constexpr PIN pins[] = {FL1, FL2, FR1, FR2};
    rc &= setupPWM(pins, MCFG::PWM_FREQUENCY, MCFG::PWM_RESOLUTION);

    _defaultSpeed = 255;//ScaledSpeedMapper::mid();
    stop();
    return rc;
  }

  void loop() {
  }

  void stop() {
    moveSingle(FL1, FL2, STOP);
    moveSingle(FR1, FR2, STOP);
  }

  // l/r: -255 to 255
  void move(int l_, int r_) {
    moveAnalogSingle(FL1, FL2, l_);
    moveAnalogSingle(FR1, FR2, r_);
  }
  
  void forward() { move(FRONT, FRONT); }
  void backward() { move(BACK, BACK); }
  void rotateLeft() { move(BACK, FRONT); }
  void rotateRight() { move(FRONT, BACK); }

protected:

  // level: -255 to 255
  // Out be too small
  // IN          OUT
  // [0,MAX]     [MIN,MAX]
  // [0,-MAX]    [-MIN,-MAX]
  void moveAnalogSingle(int pin1_, int pin2_, int speed_) {

    ScaledSpeed scaled = ScaledSpeedMapper::map(speed_);

    Serial.print("moveAnalogSingle ");
    Serial.print(speed_);
    Serial.print("->");
    Serial.println(scaled);

    if (scaled > 0 ) {
      analogWrite(pin1_, scaled);
      analogWrite(pin2_, 0);
    } else if (scaled < 0 ) {
      analogWrite(pin1_, 0);
      analogWrite(pin2_, scaled*-1);
    } else {
      analogWrite(pin1_, 0);
      analogWrite(pin2_, 0);
    }

  }

  void moveSingle(int pin1_, int pin2_, Dir dir_) {
    if (dir_ == FRONT) {
      moveAnalogSingle(pin1_, pin2_, _defaultSpeed);
    } else if (dir_ == BACK) {
      moveAnalogSingle(pin1_, pin2_, _defaultSpeed*-1);
    } else {
      moveAnalogSingle(pin1_, pin2_, 0);
    }
  }

  void moveSingleDigital(int pin1_, int pin2_, Dir dir_) {
    if (dir_ == FRONT) {
      digitalWrite(pin1_, HIGH);
      digitalWrite(pin2_, LOW);
    } else if (dir_ == BACK) {
      digitalWrite(pin1_, LOW);
      digitalWrite(pin2_, HIGH);
    } else {
      digitalWrite(pin1_, LOW);
      digitalWrite(pin2_, LOW);
    }
  }

  // l/r: FRONT / BACK / STOP
  void move(Dir l_, Dir r_) {
    moveSingle(FL1, FL2, l_);
    moveSingle(FR1, FR2, r_);
  }

};

} // namespace bcstem
