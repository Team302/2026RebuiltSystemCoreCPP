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

#include "Autopilot.h"

#include <algorithm>
#include <cmath>

#include "wpi/math/kinematics/ChassisVelocities.hpp"

using wpi::math::Rotation2d;

namespace
{
  constexpr double kZero = 0.0;
  constexpr double kOne = 1.0;
  constexpr double kHalf = 0.5;
  constexpr double kLoopPeriodSeconds = 0.020;
} // namespace

Autopilot::Autopilot(const APProfile &profile) : m_profile(profile), m_dt(kLoopPeriodSeconds) {}

Autopilot::APResult Autopilot::Calculate(const wpi::math::Pose2d &current,
                                         const wpi::math::ChassisVelocities &robotRelativeSpeeds,
                                         const APTarget &target) const
{
  wpi::math::Translation2d offset = ToTargetCoordinateFrame(
      target.GetReference().Translation() - current.Translation(), target);

  if (offset == wpi::math::Translation2d{})
  {
    return APResult{wpi::units::meters_per_second_t{kZero},
                    wpi::units::meters_per_second_t{kZero},
                    target.GetReference().Rotation()};
  }

  wpi::math::ChassisVelocities fieldRelativeVelocity = robotRelativeSpeeds.ToFieldRelative(current.Rotation());
  wpi::math::ChassisVelocities initial = ToTargetCoordinateFrame(fieldRelativeVelocity, target);
  double disp = offset.Norm().value();

  if (!target.GetEntryAngle().has_value() ||
      disp < m_profile.GetBeelineRadius().value())
  {
    wpi::math::Translation2d towardsTarget = offset / disp;
    auto targetVelocity = m_profile.GetConstraints().CalculateMaxVelocity(disp) + target.GetVelocity();
    wpi::math::ChassisVelocities goal{
        wpi::units::meters_per_second_t{towardsTarget.X().value() * targetVelocity.value()},
        wpi::units::meters_per_second_t{towardsTarget.Y().value() * targetVelocity.value()},
        wpi::units::radians_per_second_t{kZero}};
    wpi::math::ChassisVelocities out = Correct(initial, goal);
    wpi::math::ChassisVelocities velo = ToGlobalCoordinateFrame(out, target);
    wpi::math::Rotation2d rot = GetRotationTarget(current.Rotation(), target, disp);
    return APResult{velo.vx, velo.vy, rot};
  }

  wpi::math::ChassisVelocities goal = CalculateSwirlyVelocity(offset, target);
  wpi::math::ChassisVelocities out = Correct(initial, goal);
  wpi::math::ChassisVelocities velo = ToGlobalCoordinateFrame(out, target);
  wpi::math::Rotation2d rot = GetRotationTarget(current.Rotation(), target, disp);
  return APResult{velo.vx, velo.vy, rot};
}

wpi::math::Translation2d Autopilot::ToTargetCoordinateFrame(
    const wpi::math::Translation2d &coords, const APTarget &target) const
{
  wpi::math::Rotation2d entryAngle =
      target.GetEntryAngle().has_value() ? target.GetEntryAngle().value() : wpi::math::Rotation2d{};
  return coords.RotateBy(-entryAngle);
}

wpi::math::Translation2d Autopilot::ToGlobalCoordinateFrame(
    const wpi::math::Translation2d &coords, const APTarget &target) const
{
  wpi::math::Rotation2d entryAngle =
      target.GetEntryAngle().has_value() ? target.GetEntryAngle().value() : wpi::math::Rotation2d{};
  return coords.RotateBy(entryAngle);
}

wpi::math::ChassisVelocities Autopilot::ToTargetCoordinateFrame(
    const wpi::math::ChassisVelocities &velocities, const APTarget &target) const
{
  wpi::math::Rotation2d entryAngle =
      target.GetEntryAngle().has_value() ? target.GetEntryAngle().value() : wpi::math::Rotation2d{};
  return velocities.ToRobotRelative(entryAngle);
}

wpi::math::ChassisVelocities Autopilot::ToGlobalCoordinateFrame(
    const wpi::math::ChassisVelocities &velocities, const APTarget &target) const
{
  wpi::math::Rotation2d entryAngle =
      target.GetEntryAngle().has_value() ? target.GetEntryAngle().value() : wpi::math::Rotation2d{};
  return velocities.ToFieldRelative(entryAngle);
}

wpi::math::ChassisVelocities Autopilot::Correct(const wpi::math::ChassisVelocities &initial,
                                                const wpi::math::ChassisVelocities &goal) const
{
  wpi::math::Rotation2d angleOffset{};
  if (goal.vx.value() != kZero || goal.vy.value() != kZero)
  {
    angleOffset = wpi::math::Rotation2d(goal.vx.value(), goal.vy.value());
  }

  wpi::math::ChassisVelocities adjustedGoal = goal.ToRobotRelative(angleOffset);
  wpi::math::ChassisVelocities adjustedInitial = initial.ToRobotRelative(angleOffset);
  double initialI = adjustedInitial.vx.value();
  double goalI = adjustedGoal.vx.value();

  if (goalI > m_profile.GetConstraints().GetVelocity().value())
  {
    goalI = m_profile.GetConstraints().GetVelocity().value();
  }

  double adjustedI = std::min(
      goalI, Push(initialI, goalI, m_profile.GetConstraints().GetAcceleration().value()));
  return wpi::math::ChassisVelocities{
             wpi::units::meters_per_second_t{adjustedI},
             wpi::units::meters_per_second_t{kZero},
             wpi::units::radians_per_second_t{kZero}}
      .ToFieldRelative(angleOffset);
}

double Autopilot::Push(double start, double end, double accel) const
{
  double maxChange = accel * m_dt;
  if (std::abs(start - end) < maxChange)
  {
    return end;
  }
  if (start > end)
  {
    return start - maxChange;
  }
  return start + maxChange;
}

wpi::math::ChassisVelocities Autopilot::CalculateSwirlyVelocity(
    const wpi::math::Translation2d &offset, const APTarget &target) const
{
  double disp = offset.Norm().value();
  wpi::math::Rotation2d theta(offset.X().value(), offset.Y().value());
  double rads = theta.Radians().value();
  double dist = CalculateSwirlyLength(rads, disp);

  double vx = theta.Cos() - rads * theta.Sin();
  double vy = rads * theta.Cos() + theta.Sin();

  auto targetVelocity = m_profile.GetConstraints().CalculateMaxVelocity(dist) + target.GetVelocity();
  double magnitude = std::hypot(vx, vy);
  return wpi::math::ChassisVelocities{
      wpi::units::meters_per_second_t{vx / magnitude * targetVelocity.value()},
      wpi::units::meters_per_second_t{vy / magnitude * targetVelocity.value()},
      wpi::units::radians_per_second_t{kZero}};
}

double Autopilot::CalculateSwirlyLength(double theta, double radius) const
{
  if (theta == kZero)
  {
    return radius;
  }

  theta = std::abs(theta);
  double hypot = std::hypot(theta, kOne);
  double u1 = radius * hypot;
  double u2 = radius * std::log(theta + hypot) / theta;
  return kHalf * (u1 + u2);
}

wpi::math::Rotation2d Autopilot::GetRotationTarget(const wpi::math::Rotation2d &current,
                                                   const APTarget &target,
                                                   double dist) const
{
  if (!target.GetRotationRadius().has_value())
  {
    return target.GetReference().Rotation();
  }

  double radius = target.GetRotationRadius().value().value();
  if (radius > dist)
  {
    return target.GetReference().Rotation();
  }
  return current;
}

bool Autopilot::AtTarget(const wpi::math::Pose2d &current, const APTarget &target) const
{
  wpi::math::Pose2d goal = target.GetReference();
  bool okXY = std::hypot((current.X() - goal.X()).value(),
                         (current.Y() - goal.Y()).value()) <=
              m_profile.GetErrorXY().value();
  bool okTheta =
      std::abs((current.Rotation() - goal.Rotation()).Radians().value()) <=
      m_profile.GetErrorTheta().value();
  return okXY && okTheta;
}
