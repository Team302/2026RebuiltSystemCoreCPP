//====================================================================================================================================================
// Copyright 2026 Lake Orion Robotics FIRST Team 302
//
// Permission is hereby granted, free of charge, to any person obtaining a copy of this software and associated documentation files (the "Software"),
// to deal in the Software without restriction, including without limitation the rights to use, copy, modify, merge, publish, distribute, sublicense,
// and/or sell copies of the Software, and to permit persons to whom the Software is furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF
// MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM,
// DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE
// OR OTHER DEALINGS IN THE SOFTWARE.
//====================================================================================================================================================

#pragma once

#include "wpi/units/acceleration.hpp"
#include "wpi/units/velocity.hpp"

class APConstraints
{
public:
  APConstraints();
  APConstraints(wpi::units::velocity::meters_per_second_t velocity,
                wpi::units::acceleration::meters_per_second_squared_t acceleration,
                double jerkMetersPerSecondCubed);
  APConstraints(wpi::units::acceleration::meters_per_second_squared_t acceleration,
                double jerkMetersPerSecondCubed);

  APConstraints WithVelocity(wpi::units::velocity::meters_per_second_t newVelocity) const;
  APConstraints WithAcceleration(wpi::units::acceleration::meters_per_second_squared_t newAcceleration) const;
  APConstraints WithJerkMetersPerSecondCubed(double newJerkMetersPerSecondCubed) const;

  wpi::units::velocity::meters_per_second_t GetVelocity() const;
  wpi::units::acceleration::meters_per_second_squared_t GetAcceleration() const;
  double GetJerkMetersPerSecondCubed() const;

  wpi::units::velocity::meters_per_second_t CalculateMaxVelocity(double dist) const;

private:
  wpi::units::velocity::meters_per_second_t AccelerationConstrainedVelocity(double dist) const;
  wpi::units::velocity::meters_per_second_t JerkMetersPerSecondCubedConstrainedVelocity(double dist) const;

  wpi::units::velocity::meters_per_second_t m_velocity;
  wpi::units::acceleration::meters_per_second_squared_t m_acceleration;
  double m_jerkMetersPerSecondCubed;
  double m_x0;
  double m_v0;
};
