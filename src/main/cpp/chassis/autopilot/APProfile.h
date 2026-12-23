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

#include "wpi/units/angle.hpp"
#include "wpi/units/length.hpp"

#include "APConstraints.h"

class APProfile
{
public:
  explicit APProfile(const APConstraints &constraints);

  APProfile &WithErrorXY(wpi::units::length::meter_t errorXY);
  APProfile &WithErrorTheta(wpi::units::angle::radian_t errorTheta);
  APProfile &WithConstraints(const APConstraints &constraints);
  APProfile &WithBeelineRadius(wpi::units::length::meter_t beelineRadius);

  wpi::units::length::meter_t GetErrorXY() const;
  wpi::units::angle::radian_t GetErrorTheta() const;
  const APConstraints &GetConstraints() const;
  APConstraints &GetConstraints();
  wpi::units::length::meter_t GetBeelineRadius() const;

private:
  APConstraints m_constraints;
  wpi::units::length::meter_t m_errorXY;
  wpi::units::angle::radian_t m_errorTheta;
  wpi::units::length::meter_t m_beelineRadius;
};
