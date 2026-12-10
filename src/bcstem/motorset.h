#pragma once

// Set MIN_OUTPUT, so that the motor is more responsive to INPUT.  Dead-zone

namespace bcstem {

template<typename CFG, PIN L1, PIN L2, PIN LPWM, PIN R1, PIN R2, PIN RPWM>
class MotorSet6612T {
using MCFG = typename CFG::Motor;

using ScaledSpeedMapper = ScaledSpeedMapperT<MCFG::LOGICAL_MAX, MCFG::SCALED_LB, MCFG::SCALED_UB>;

enum Dir : int8_t {
  FRONT = 1,
  BACK = -1,
  STOP = 0
};
public:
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

  void stop() {
    moveAnalogSingle(L1, L2, LPWM, 0);
    moveAnalogSingle(R1, R2, RPWM, 0);
  }

  void setSpeed(Speed speed_) {
    _defaultSpeed = ScaledSpeedMapper::map(speed_);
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

  // l/r: -255 to 255
  void moveAnalog(Speed lSpeed_, Speed rSpeed_) {
    moveAnalogSingle(L1, L2, LPWM, lSpeed_);
    moveAnalogSingle(R1, R2, RPWM, rSpeed_);
  }

  void forward() {
    moveAnalog(_defaultSpeed, _defaultSpeed);
  }

  void backward() {
    moveAnalog(_defaultSpeed*-1, _defaultSpeed*-1);
  }

  void rotateLeft() {
    moveAnalog(_defaultSpeed*-1, _defaultSpeed);
  }

  void rotateRight() {
    moveAnalog(_defaultSpeed, _defaultSpeed*-1);
  }
  
private:
  Speed _defaultSpeed;

};


template<typename CFG, int FL1, int FL2, int FR1, int FR2>
class MotorSet8833T {

using MCFG = typename CFG::Motor;

using ScaledSpeedMapper = ScaledSpeedMapperT<MCFG::LOGICAL_MAX, MCFG::SCALED_LB, MCFG::SCALED_UB>;

enum Dir : int8_t {
  FRONT = 1,
  BACK = -1,
  STOP = 0
};

public:

  bool setup() {
    bool rc = true;
    Serial.println("MotorSet8833T::setup");

    constexpr PIN pins[] = {FL1, FL2, FR1, FR2};
    rc &= setupPWM(pins, MCFG::PWM_FREQUENCY, MCFG::PWM_RESOLUTION);

    _defaultSpeed = 255;//ScaledSpeedMapper::mid();
    stop();
    return rc;
  }

  void stop() {
    moveSingle(FL1, FL2, STOP);
    moveSingle(FR1, FR2, STOP);
  }

  void setSpeed(Speed speed_) {
    _defaultSpeed = ScaledSpeedMapper::map(speed_);
  }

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

  // l/r: -255 to 255
  void moveAnalog(int l_, int r_) {
    moveAnalogSingle(FL1, FL2, l_);
    moveAnalogSingle(FR1, FR2, r_);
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

  void forward() {
    move(FRONT, FRONT);
  }

  void backward() {
    move(BACK, BACK);
  }

  void rotateLeft() {
    move(BACK, FRONT);
  }

  void rotateRight() {
    move(FRONT, BACK);
  }

private:
  Speed _defaultSpeed;

};

} // namespace bcstem
