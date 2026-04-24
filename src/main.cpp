#include <Arduino.h>
#include "MultiMotorConfig.h"

void setup() {
    MultiMotor_Init();
}

void loop() {
    MultiMotor_Loop();
}