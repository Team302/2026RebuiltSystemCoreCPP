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

#include "wpi/math/geometry/Pose2d.hpp"
#include "wpi/math/geometry/Rotation2d.hpp"
#include "wpi/math/geometry/Translation2d.hpp"
#include "wpi/math/kinematics/ChassisVelocities.hpp"
#include "wpi/units/velocity.hpp"

#include "APProfile.h"
#include "APTarget.h"

class Autopilot
{
public:
  struct APResult
  {
    wpi::units::meters_per_second_t vx;
    wpi::units::meters_per_second_t vy;
    wpi::math::Rotation2d targetAngle;
  };

  explicit Autopilot(const APProfile &profile);

  APResult Calculate(const wpi::math::Pose2d &current,
                     const wpi::math::ChassisVelocities &robotRelativeSpeeds,
                     const APTarget &target) const;

  bool AtTarget(const wpi::math::Pose2d &current, const APTarget &target) const;

private:
  wpi::math::Translation2d ToTargetCoordinateFrame(const wpi::math::Translation2d &coords,
                                                   const APTarget &target) const;

  wpi::math::ChassisVelocities ToTargetCoordinateFrame(const wpi::math::ChassisVelocities &velocities,
                                                       const APTarget &target) const;

  wpi::math::ChassisVelocities ToGlobalCoordinateFrame(const wpi::math::ChassisVelocities &velocities,
                                                       const APTarget &target) const;

  wpi::math::ChassisVelocities Correct(const wpi::math::ChassisVelocities &initial,
                                       const wpi::math::ChassisVelocities &goal) const;

  double Push(double start, double end, double accel) const;

  wpi::math::ChassisVelocities CalculateSwirlyVelocity(const wpi::math::Translation2d &offset,
                                                       const APTarget &target) const;

  double CalculateSwirlyLength(double theta, double radius) const;

  wpi::math::Rotation2d GetRotationTarget(const wpi::math::Rotation2d &current,
                                          const APTarget &target,
                                          double dist) const;

  APProfile m_profile;
  double m_dt;
};
