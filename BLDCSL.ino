#include <Arduino.h>
#include "BrushlessMotorController.h"
#include "BrushlessMotorTrapezoidalController.h"

void setup()
{
  //brushlessMotorControllerSetup();
  BrushlessMotorTrapezoidalControllerSetup();
}

void loop()
{
  //brushlessMotorControllerLoop();
  BrushlessMotorTrapezoidalControllerLoop();
}
