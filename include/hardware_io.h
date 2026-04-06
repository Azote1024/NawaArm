#pragma once

#include <Arduino.h>

void initializeHardware();
float readPressureKPa(uint8_t analogPin);
int readJointAngleRawAdc(uint8_t jointIndex);
float readJointAngleRad(uint8_t jointIndex);
void setMuscleValve(uint8_t muscleIndex, bool supplyOn, bool exhaustOn);
void setAllValvesOff();
