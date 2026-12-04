#include <Arduino.h>

int emitterPin = 33;
int recieverPin = 41;
int val;
int _in1 = 2;
int _in2 = 3;
int _out1 = 23;
int _out2 = 22;
int _stby = 1;
int _offset = 1;

void drive(int speed) {
  digitalWrite(_stby, HIGH);

  analogWrite(_in1, 0);
  analogWrite(_in2, 0);
  digitalWrite(_in1, LOW);
  digitalWrite(_in2, LOW);

  if (speed * _offset > 0) {
    digitalWrite(_in2, LOW);
    analogWrite(_in1, std::abs(speed));
  } else if (speed * _offset < 0) {
    digitalWrite(_in1, LOW);
    analogWrite(_in2, std::abs(speed));
  } else {
    digitalWrite(_in1, LOW);
    digitalWrite(_in2, LOW);
  }
}

void brake() {
  digitalWrite(_in1, HIGH);
  digitalWrite(_in2, HIGH);
}