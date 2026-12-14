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

#include "opmodes/auton/AutonOpMode.h"
#include <string>

/// @brief Default autonomous routine for the blue alliance.
///
/// Uses BlueDefaultFile.xml and is identified as a non-competition default
/// routine until its competition readiness is updated.
class BlueDefault : public AutonOpMode
{

public:
    /// @brief Constructs the blue default autonomous routine.
    BlueDefault();
    /// @brief Destructs the blue default autonomous routine.
    ~BlueDefault() override;

    /// @brief Reports whether this routine is enabled for competition use.
    /// @return true when the routine is competition-ready.
    bool IsCompetitionAuton() const override;

    /// @brief Reports the alliance associated with this routine.
    /// @return true because this routine is for the blue alliance.
    bool IsBlueAuton() const override;
};
