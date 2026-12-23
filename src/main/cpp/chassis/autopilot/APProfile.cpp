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

#include "APProfile.h"

using wpi::units::angle::radian_t;
using wpi::units::length::meter_t;

namespace
{
  constexpr double kZero = 0.0;
} // namespace

APProfile::APProfile(const APConstraints &constraints)
    : m_constraints(constraints),
      m_errorXY(kZero),
      m_errorTheta(kZero),
      m_beelineRadius(kZero) {}

APProfile &APProfile::WithErrorXY(meter_t errorXY)
{
  m_errorXY = errorXY;
  return *this;
}

APProfile &APProfile::WithErrorTheta(radian_t errorTheta)
{
  m_errorTheta = errorTheta;
  return *this;
}

APProfile &APProfile::WithConstraints(const APConstraints &constraints)
{
  m_constraints = constraints;
  return *this;
}

APProfile &APProfile::WithBeelineRadius(meter_t beelineRadius)
{
  m_beelineRadius = beelineRadius;
  return *this;
}

meter_t APProfile::GetErrorXY() const
{
  return m_errorXY;
}

radian_t APProfile::GetErrorTheta() const
{
  return m_errorTheta;
}

const APConstraints &APProfile::GetConstraints() const
{
  return m_constraints;
}

APConstraints &APProfile::GetConstraints()
{
  return m_constraints;
}

meter_t APProfile::GetBeelineRadius() const
{
  return m_beelineRadius;
}
