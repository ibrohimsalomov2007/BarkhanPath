// Barkhan's Pathing - the basic sketch for any robot (tank or mecanum).
//
// 1. Upload this sketch.
// 2. Join the WiFi network "BarkhanPath" (password: pathing123) and open http://192.168.4.1
// 3. Setup page: choose your drivetrain, motor driver, localizer (pods / encoders), IMU and pins.
//    Press "Save & reboot".
// 4. Tune page, in order (same procedure as Pedro Pathing 3):
//      Drivetrain  - check each motor's direction
//      Localizer   - push the robot forward / left, spin it 180 degrees
//      Foresight   - the robot measures its speeds, braking and gains by itself
// 5. Tests page: Line, Curve, Hold... then draw your own paths on the Paths page.
//
// Every setting is stored on the board, so this code never needs to change.

#include <BarkhanPath.h>

BarkhanPath robot;

void setup() {
  Serial.begin(115200);
  robot.begin();
}

void loop() {
  robot.update();  // keep loop() fast: no long delay() calls
}
