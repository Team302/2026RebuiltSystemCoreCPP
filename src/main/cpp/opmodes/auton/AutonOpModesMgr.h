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

#include "opmodes/IDragonOpModesMgr.h"
#include "opmodes/auton/AutonOpMode.h"
#include "wpi/framework/OpModeRobot.hpp"
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>

class Robot;

/// @brief Manages registration of alliance-specific autonomous op modes.
///
/// Holds the available autonomous modes and registers only the modes that
/// match the active Driver Station alliance and competition availability.
class AutonOpModesMgr : public IDragonOpModesMgr
{

public:
    /// @brief Metadata and factory used to register an autonomous op mode.
    struct AutonOpModeEntry
    {
        /// @brief Representative op-mode instance used to inspect its attributes.
        std::unique_ptr<AutonOpMode> opMode;
        /// @brief Name displayed in the Driver Station op-mode selection.
        std::string name;
        /// @brief Optional group used to organize the op mode in the Driver Station.
        std::string group;
        /// @brief Optional description displayed for the op mode.
        std::string description;
        /// @brief Factory that creates a new op-mode instance when selected.
        wpi::OpModeRobotBase::OpModeFactory factory;
    };

    /// @brief Default construction is disabled because a robot instance is required.
    AutonOpModesMgr() = delete;
    /// @brief Constructs the manager and initializes the available op modes.
    /// @param robot Robot instance used to register and publish op modes.
    AutonOpModesMgr(wpi::OpModeRobot<Robot> &robot);
    /// @brief Destructs the autonomous op-mode manager.
    ~AutonOpModesMgr();

    /// @brief Registers alliance-appropriate autonomous op modes with the robot.
    ///
    /// The available op modes are filtered by alliance and, when connected to
    /// the field, by whether the op mode is marked for competition use.
    void AddOpModes() override;

private:
    wpi::OpModeRobot<Robot> &m_robot;
    std::vector<AutonOpModeEntry> m_autonOpModes;
};
