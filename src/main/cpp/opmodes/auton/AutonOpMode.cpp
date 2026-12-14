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

#include "opmodes/auton/AutonOpMode.h"
#include "auton/AutonPreviewer.h"
#include "auton/CyclePrimitives.h"
#include "chassis/generated/CommandSwerveDrivetrain.h"
#include "feedback/DriverFeedback.h"
#include "mechanisms/Intake/Intake.h"
#include "mechanisms/Launcher/Launcher.h"
#include "pugixml/pugixml.hpp"
#include "sys/stat.h"
#include "utils/logging/debug/Logger.h"
#include <string>

using std::string;

/// @brief Constructs an autonomous operation mode for the selected routine file.
/// @param autonFileName Path or name of the autonomous XML file.
AutonOpMode::AutonOpMode(std::string autonFileName) : PeriodicOpMode(),
                                                      m_selectedAutonFileName(autonFileName)
{
    // Validate the file
    auto fileExists = FileExists(autonFileName);
    auto fileValid = FileValid(autonFileName);

    ProvideDriverFeedback(fileExists, fileValid);

    if (!fileExists || !fileValid)
    {
        Logger::GetLogger()->LogData(LOGGER_LEVEL::ERROR, string("AutonOpMode"), string("Invalid Auton File"), autonFileName);
        return;
    }

    // Parse the File and Create Parameter (CyclePrimitives Constructure and Init)
    m_cyclePrims = new CyclePrimitives(autonFileName);
    m_cyclePrims->Init();

    // Preview the Auton File on the dashboard (AutonPreviewer)
    m_previewer = new AutonPreviewer(autonFileName);
}

/// @brief Destroys the autonomous operation mode.
AutonOpMode::~AutonOpMode()
{
    delete m_cyclePrims;
    m_cyclePrims = nullptr;

    delete m_previewer;
    m_previewer = nullptr;
}

/// @brief Runs periodic disabled-mode processing.
void AutonOpMode::DisabledPeriodic()
{
    // Update preview on the dashboard???
}

/// @brief Starts autonomous operation-mode processing.
void AutonOpMode::Start()
{
}

/// @brief Runs one periodic update of the operation mode.
void AutonOpMode::Periodic()
{
    // CyclePrimitives::Run()
}

/// @brief Ends autonomous operation-mode processing (going from auton periodic to disabled mode).
void AutonOpMode::End()
{
}

/// @brief Checks whether a file exists at the specified path.
/// @param name Path or name of the file to check.
/// @return True if the file exists; otherwise false.
bool AutonOpMode::FileExists(const std::string &name)
{
    struct stat buffer;
    return (stat(name.c_str(), &buffer) == 0);
}

/// @brief Checks whether an XML file can be parsed successfully.
/// @param name Path or name of the XML file to validate.
/// @return True if the file loads successfully; otherwise false.
bool AutonOpMode::FileValid(const std::string &name)
{

    pugi::xml_document doc;
    pugi::xml_parse_result result = doc.load_file(name.c_str());
    if (result)
    {
        return true;
    }
    Logger::GetLogger()->LogData(LOGGER_LEVEL::ERROR, string("AutonOpMode"), string("FileInvalid: Description ") + name, string(result.description()));
    Logger::GetLogger()->LogData(LOGGER_LEVEL::ERROR, string("AutonOpMode"), string("FileInvalid: Offset ") + name, static_cast<int>(result.offset));
    return false;
}

/// @brief Sets the autonomous XML file for this operation mode.
/// @param autonFile Path or name of the selected autonomous XML file.
void AutonOpMode::SetSelectedAutonFile(std::string autonFile)
{
    m_selectedAutonFileName = autonFile;
}

/// @brief Provides dashboard and driver feedback for autonomous file validation.
/// @param fileExists True if the selected autonomous file exists.
/// @param fileValid True if the selected autonomous file contains valid XML.
void AutonOpMode::ProvideDriverFeedback(bool fileExists, bool fileValid)
{
    DriverFeedback::GetInstance()->SetIsValidAutonFile(fileExists && fileValid);

    auto table = wpi::nt::NetworkTableInstance::GetDefault().GetTable("auton file");
    table.get()->PutBoolean("File Exists", fileExists);
    table.get()->PutBoolean("File Valid", fileValid);
    table.get()->PutString("actual file", m_selectedAutonFileName);
}
