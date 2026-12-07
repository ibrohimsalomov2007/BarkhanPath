// Barkhan's Pathing - easy-to-use advanced path following for mobile robots
// (mecanum and tank), with a built-in tuning web page. Follower and tuners ported
// from Pedro Pathing 3 (BSD-3-Clause, see LICENSE-PEDRO).
//
//   #include <BarkhanPath.h>
//   BarkhanPath robot;
//   void setup() { robot.begin(); }
//   void loop()  { robot.update(); }
//
// Then connect to the "BarkhanPath" WiFi network and open http://192.168.4.1
#pragma once

#include "core/Config.h"
#include "core/Path.h"
#include "core/RPMath.h"
#include "core/Robot.h"

#if defined(ESP32)
#include "platform/esp32/BarkhanPathEsp32.h"
#else
#error "BarkhanPath (Barkhan's Pathing) currently supports the ESP32 family (ESP32, S2, S3, C3, C6). Support for more boards is planned."
#endif
