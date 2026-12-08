//====================================================================================================================================================
// Copyright 2025 Lake Orion Robotics FIRST Team 302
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

#include <string>

// FRC Includes
#include "wpi/math/geometry/Pose2d.hpp"
#include "wpi/math/geometry/Rotation2d.hpp"
#include "wpi/math/kinematics/ChassisAccelerations.hpp"
#include "wpi/math/kinematics/ChassisVelocities.hpp"
#include "wpi/math/trajectory/HolonomicSample.hpp"
#include "wpi/math/trajectory/HolonomicTrajectory.hpp"
#include "wpi/units/angle.hpp"
#include "wpi/units/angular_velocity.hpp"
#include "wpi/units/velocity.hpp"

// Team302 Includes
#include "auton/AutonPreviewer.h"
#include "auton/AutonSelector.h"
#include "auton/PrimitiveEnums.h"
#include "auton/PrimitiveParams.h"
#include "auton/PrimitiveParser.h"
#include "auton/drivePrimitives/AutonUtils.h"
#include "chassis/ChassisConfigMgr.h"
#include "chassis/generated/CommandSwerveDrivetrain.h"
#include "utils/logging/debug/Logger.h"
#include "wpi/framework/RobotBase.hpp"

// Thirdparty includes
using std::string;
using wpi::math::ChassisVelocities;
using wpi::math::Rotation2d;

AutonPreviewer::AutonPreviewer(CyclePrimitives *cyclePrims) : m_selector(cyclePrims->GetAutonSelector()),
                                                              m_prevChoice(""),
                                                              m_field(DragonField::GetInstance())
{
}

void AutonPreviewer::CheckCurrentAuton()
{

    std::string currentChoice = m_selector->GetSelectedAutoFile();

    // If the robot is not disabled, clear the field and return
    if (!wpi::RobotBase::IsDisabled())
    {
        m_field->ResetField();
        m_prevChoice = ""; // Optional: force re-population once disabled again
        return;
    }

    if (currentChoice != m_prevChoice)
    {
        PopulateField();
        m_prevChoice = currentChoice;
    }
}

void AutonPreviewer::PopulateField()
{
    auto trajectories = GetTrajectories();
    m_field->ResetField();
    for (unsigned int i = 0; i < trajectories.size(); i++)
    {
        m_field->AddTrajectory("traj" + std::to_string(i), trajectories[i]);
    }
}

std::vector<wpi::math::HolonomicTrajectory> AutonPreviewer::GetTrajectories()
{
    std::vector<wpi::math::HolonomicTrajectory> trajectories;

    auto chassis = ChassisConfigMgr::GetInstance()->GetSwerveChassis();
    if (chassis == nullptr)
    {
        return trajectories;
    }

    auto params = PrimitiveParser::ParseXML(m_selector->GetSelectedAutoFile());

    for (const auto &param : params)
    {
        if (param->GetID() != PRIMITIVE_IDENTIFIER::TRAJECTORY_DRIVE)
        {
            continue;
        }

        auto trajectory = AutonUtils::GetTrajectoryFromPathFile(param->GetTrajectoryName());
        if (!trajectory.has_value())
        {
            continue;
        }

        std::vector<wpi::math::HolonomicSample> samples;
        samples.reserve(trajectory->samples.size());

        for (const auto &choreoSample : trajectory->samples)
        {
            wpi::math::HolonomicSample sample{
                choreoSample.timestamp,
                choreoSample.GetPose(),
                wpi::math::ChassisVelocities{choreoSample.vx, choreoSample.vy, choreoSample.omega},
                wpi::math::ChassisAccelerations{choreoSample.ax, choreoSample.ay, choreoSample.alpha}};

            samples.emplace_back(sample);
        }

        if (!samples.empty())
        {
            trajectories.emplace_back(wpi::math::HolonomicTrajectory{std::move(samples)});
        }
    }

    for (auto *param : params)
    {
        if (param == nullptr)
        {
            continue;
        }

        for (const auto &zone : param->GetZones())
        {
            delete zone.first;
        }

        delete param;
    }

    return trajectories;
}