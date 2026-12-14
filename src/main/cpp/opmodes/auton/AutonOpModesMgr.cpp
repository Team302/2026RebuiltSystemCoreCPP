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

#include "opmodes/auton/AutonOpModesMgr.h"
#include "Robot.h"
#include "opmodes/auton/BlueDefault.h"
#include "opmodes/auton/RedDefault.h"
#include "utils/logging/debug/Logger.h"
#include "wpi/driverstation/MatchState.hpp"
#include "wpi/driverstation/RobotState.hpp"
#include <string>
using std::string;

/// @brief Constructs the manager and initializes every known autonomous op mode.
/// @param robot Robot instance that receives registered op-mode entries.
AutonOpModesMgr::AutonOpModesMgr(wpi::OpModeRobot<Robot> &robot) : IDragonOpModesMgr(),
                                                                   m_robot(robot)
{
    // Each entry owns an inspection instance and a factory for later mode creation.

    m_autonOpModes.emplace_back(AutonOpModeEntry{
        std::make_unique<BlueDefault>(),
        "Blue Default",
        "Blue Autonomous",
        "Square on the Blue side",
        []
        { return std::make_unique<BlueDefault>(); }});

    m_autonOpModes.emplace_back(AutonOpModeEntry{
        std::make_unique<RedDefault>(),
        "Red Default",
        "Red Autonomous",
        "Square on the Red side",
        []
        { return std::make_unique<RedDefault>(); }});
}

AutonOpModesMgr::~AutonOpModesMgr()
{
}

/// @brief Registers modes for the current alliance and publishes the op-mode list.
void AutonOpModesMgr::AddOpModes()
{
    auto alliance = wpi::MatchState::GetAlliance();
    if (!alliance.has_value())
    {
        m_robot.PublishOpModes();
        return;
    }

    auto isAtComp = wpi::RobotState::IsFMSAttached();

    // Filter each registered entry by alliance and competition readiness.
    for (const auto &entry : m_autonOpModes)
    {
        bool correctAlliance = entry.opMode->IsBlueAuton()
                                   ? alliance.value() == wpi::Alliance::BLUE
                                   : alliance.value() == wpi::Alliance::RED;

        if (correctAlliance)
        {
            if (isAtComp && !entry.opMode->IsCompetitionAuton())
                continue;

            m_robot.AddOpModeFactory(wpi::RobotMode::AUTONOMOUS,
                                     entry.name,
                                     entry.group,
                                     entry.description,
                                     entry.factory);
        }
    }

    m_robot.PublishOpModes(); // this will get moved
}