// Barkhan's Pathing - Hardware Abstraction Layer interfaces.
// Each board family implements these; everything in core/ only talks to them.
#pragma once
#include <cstdint>

namespace bp {

class IMotor {
 public:
  virtual ~IMotor() = default;
  virtual void setPower(float power) = 0;  // -1.0 .. 1.0
  // What the motor does at zero power: true = short brake, false = coast.
  virtual void setZeroBrake(bool brake) { (void)brake; }
};

class IEncoder {
 public:
  virtual ~IEncoder() = default;
  virtual int32_t ticks() = 0;
  // Only used by single-channel encoders, which can't sense direction.
  virtual void setDirectionHint(int8_t dir) { (void)dir; }
};

class IImu {
 public:
  virtual ~IImu() = default;
  virtual bool ok() const = 0;
  virtual void update() {}       // called every loop
  virtual float heading() = 0;   // radians, counter-clockwise positive (may exceed +-pi)
};

}  // namespace bp
