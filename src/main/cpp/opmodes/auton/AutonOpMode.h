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

#include "wpi/opmode/PeriodicOpMode.hpp"
#include <string>

class AutonPreviewer;
class CyclePrimitives;

/// @brief Base class for autonomous operating modes.
///
/// An autonomous op mode selects an XML auton routine and participates in
/// WPILib's periodic op-mode lifecycle. Derived classes identify whether the
/// routine is competition-ready and which alliance it belongs to.
class AutonOpMode : public wpi::PeriodicOpMode
{

public:
    /// @brief Default construction is disabled because an auton XML file is required.
    AutonOpMode() = delete;
    /// @brief Constructs the op mode and selects its auton XML file.
    /// @param autonFileName Name of the autonomous XML routine file.
    AutonOpMode(std::string autonFileName);
    /// @brief Destructs the autonomous op mode.
    ~AutonOpMode();

    /// @brief Runs periodic processing while the robot is disabled.
    void DisabledPeriodic() override;
    /// @brief Starts the autonomous routine when the op mode is selected.
    void Start() override;
    /// @brief Runs the autonomous routine periodically.
    void Periodic() override;
    /// @brief Ends and cleans up the autonomous routine.
    void End() override;

    /// @brief Reports whether this routine is safe and intended for competition use.
    /// @return true when the routine may be registered while an FMS is attached.
    virtual bool IsCompetitionAuton() const = 0;

    /// @brief Reports whether this routine belongs to the blue alliance.
    /// @return true for a blue-alliance routine; false for a red-alliance routine.
    virtual bool IsBlueAuton() const = 0;

    /// @brief Reports whether this routine belongs to the red alliance.
    /// @return true for a red-alliance routine.
    bool IsRedAuton() const { return !IsBlueAuton(); };

protected:
    void SetSelectedAutonFile(std::string autonFile);

private:
    bool FileExists(const std::string &name);
    bool FileValid(const std::string &name);
    void ProvideDriverFeedback(bool fileExists, bool fileValid);

    std::string m_selectedAutonFileName;

    CyclePrimitives *m_cyclePrims = nullptr;
    AutonPreviewer *m_previewer = nullptr;
};
