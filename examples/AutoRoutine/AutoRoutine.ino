// Barkhan's Pathing - an autonomous routine in code.
//
// Tune the robot on the web page first (see the Robot example).
// Draw paths on the Paths page and press "Export code" to get them as C++.
// The routine starts when you press the BOOT button (GPIO 0) on the board.
//
// Units: meters and degrees. x is forward from where the robot starts, y is left,
// angles are counter-clockwise.

#include <BarkhanPath.h>

BarkhanPath robot;
const int START_BUTTON = 0;  // BOOT button on most ESP32 boards

void runAuto() {
  robot.setPose(0, 0, 0);

  // 1. Curve forward and to the left, facing the direction of travel
  bp::Path toGoal = bp::curve({{0, 0}, {0.6, 0}, {0.6, 0.5}}).tangent();
  robot.follow(toGoal);
  robot.waitUntilDone();

  // 2. A chain: S-curve then a straight line. On a mecanum robot the heading
  //    turns from 90 to 0 degrees along the way (a tank faces where it drives).
  bp::Path chain = bp::chain({
      bp::curve({{0.6, 0.5}, {0.6, 1.0}, {1.2, 1.0}, {1.2, 1.5}}),
      bp::line({1.2, 1.5}, {1.8, 1.5}),
  });
  if (robot.config().mecanum()) chain.linear(90, 0);
  else chain.tangent();
  robot.follow(chain);
  robot.waitUntilDone();

  // 3. Turn around and drive straight back to the start
  robot.turnTo(180);
  robot.waitUntilDone();
  robot.goTo(0, 0);
  robot.waitUntilDone();
  robot.turnTo(0);
  robot.waitUntilDone();

  Serial.printf("Done at x=%.3f y=%.3f heading=%.1f\n", robot.x(), robot.y(), robot.headingDeg());
}

void setup() {
  Serial.begin(115200);
  pinMode(START_BUTTON, INPUT_PULLUP);
  robot.begin();
}

void loop() {
  robot.update();
  if (digitalRead(START_BUTTON) == LOW && !robot.isBusy()) {
    delay(500);
    runAuto();
  }
}
