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

#include <optional>

#include "wpi/math/geometry/Pose2d.hpp"
#include "wpi/math/geometry/Rotation2d.hpp"
#include "wpi/units/length.hpp"
#include "wpi/units/velocity.hpp"

using wpi::math::Rotation2d;

class APTarget
{
public:
  explicit APTarget(const wpi::math::Pose2d &pose);

  APTarget WithReference(const wpi::math::Pose2d &reference) const;
  APTarget WithEntryAngle(const wpi::math::Rotation2d &entryAngle) const;
  APTarget WithVelocity(wpi::units::velocity::meters_per_second_t velocity) const;
  APTarget WithRotationRadius(wpi::units::length::meter_t radius) const;

  const wpi::math::Pose2d &GetReference() const;
  const std::optional<wpi::math::Rotation2d> &GetEntryAngle() const;
  wpi::units::velocity::meters_per_second_t GetVelocity() const;
  const std::optional<wpi::units::length::meter_t> &GetRotationRadius() const;

  APTarget Clone() const;
  APTarget WithoutEntryAngle() const;

private:
  wpi::math::Pose2d m_reference;
  std::optional<wpi::math::Rotation2d> m_entryAngle;
  wpi::units::velocity::meters_per_second_t m_velocity;
  std::optional<wpi::units::length::meter_t> m_rotationRadius;
};
