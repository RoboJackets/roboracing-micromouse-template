
#include "IRSensor.h"
#include <Arduino.h>

void IRSensor::begin() {
    if (EMIT < 0 || RECV < 0) {
        return;
    }

    pinMode(EMIT, OUTPUT);
    pinMode(RECV, INPUT);

    digitalWrite(EMIT, LOW);
}

int IRSensor::readPost() const {
    if (EMIT < 0 || RECV < 0) {
        return 0;
    }

    digitalWrite(EMIT, LOW);
    delayMicroseconds(200);
    int ambient = analogRead(RECV);

    digitalWrite(EMIT, HIGH);
    delayMicroseconds(200);
    int illuminated = analogRead(RECV);

    digitalWrite(EMIT, LOW);

    int signal = illuminated - ambient;

    return signal > 0 ? signal : 0;
}
