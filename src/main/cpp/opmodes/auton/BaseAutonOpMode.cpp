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

#include "opmodes/auton/BaseAutonOpMode.h"

#include "Robot.h"
#include "auton/CyclePrimitives.h"
#include "utils/PeriodicLooper.h"

BaseAutonOpMode::BaseAutonOpMode(Robot &robot) : m_robot{robot}
{
}

BaseAutonOpMode::~BaseAutonOpMode()
{
}

/// @brief Auton start behavior. Initializes cycle primitives, starts the auton PeriodicLooper state, and starts the vision rewind if needed.
void BaseAutonOpMode::Start()
{
    // wpi::SetCurrentThreadPriority(15); // Systemcore To Do: deprecated and they don't recommend changing thread priority unless you are a expert

    // Remove this once we switch to OpMode-based cycle primitives management
    CyclePrimitives *cyclePrims = m_robot.GetCyclePrimitives();
    if (cyclePrims != nullptr)
    {
        cyclePrims->Init();
    }
    PeriodicLooper::GetInstance()->AutonRunCurrentState();

    m_robot.StartRewindOnFirstFMSEnable();
}

/// @brief Auton periodic behavior. Runs the cycle primitives and updates the auton PeriodicLooper state.
void BaseAutonOpMode::Periodic()
{
    // Remove this once we switch to OpMode-based cycle primitives management
    CyclePrimitives *cyclePrims = m_robot.GetCyclePrimitives();
    if (cyclePrims != nullptr)
    {
        cyclePrims->Run();
    }
    PeriodicLooper::GetInstance()->AutonRunCurrentState();
}

void BaseAutonOpMode::End()
{
}

void BaseAutonOpMode::DisabledPeriodic()
{
}
