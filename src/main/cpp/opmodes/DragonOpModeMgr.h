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

#include "Robot.h"
#include <string_view>

/// @class DragonOpModeMgr
/// @brief Abstract base for managers that register a group of OpModes of one robot mode (e.g. teleop or auton) with the Robot.
class DragonOpModeMgr
{
public:
    /// @param robot Robot that the OpModes are registered with.
    /// @param mode Robot mode the OpModes run in.
    DragonOpModeMgr(Robot &robot, wpi::RobotMode mode) : m_robot{robot}, m_mode{mode}
    {
    }
    virtual ~DragonOpModeMgr() = default;

    /// @brief Registers this manager's OpModes with the Robot. Implemented by each concrete manager.
    virtual void AddOpModes() = 0;

protected:
    /// @brief Registers OpModeT with the Robot under this manager's robot mode. The framework constructs it when selected on the DS.
    template <typename OpModeT>
    void AddOpMode(std::string_view name, std::string_view group = {}, std::string_view description = {})
    {
        m_robot.AddOpMode<OpModeT>(m_mode, name, group, description);
    }

    Robot &m_robot;
    wpi::RobotMode m_mode;
};
