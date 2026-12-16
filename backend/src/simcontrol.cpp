#include "simcontrol.h"
#include "logger.h"
#include "Automation/adaptiveDescentController.h"
#include "Automation/attitudeController.h"
#include "Controller/pd_controller.h"

#include <iostream>
#include <stdexcept>

//***********************************************************
//*************        Private                   ************
//***********************************************************
void simcontrol::buildSimulationEnvironment(double t)
{
    // Instance classes
    landerSpacecraft    = std::make_unique<spacecraft>(spacecraftConfig_, missionContext_);
    inputArbiter_       = std::make_unique<InputArbiter>();
}

customSpacecraft simcontrol::loadSpacecraftFromJsonString(const std::string& jsonString)
{
    nlohmann::json config;

    try
    {
        config = nlohmann::json::parse(jsonString);
    }
    catch (const nlohmann::json::parse_error& e)
    {
        throw std::runtime_error(
            std::string("JSON parse error: ") + e.what());
    }

    // Validate root structure
    if (!config.is_object())
    {
        throw std::runtime_error("Invalid JSON: expected spacecraft object");
    }

    std::cout << "simcontrol[loadSpacecraftFromJsonString]: Successfully parsed spacecraft config string"
              << std::endl;

    return jsonConfigReader::parseLander(config);
}

MissionContext simcontrol::loadMissionDataFromJsonString(const std::string& jsonString)
{
    nlohmann::json config;

    try
    {
        config = nlohmann::json::parse(jsonString);
    }
    catch (const nlohmann::json::parse_error& e)
    {
        throw std::runtime_error(
            std::string("JSON parse error: ") + e.what());
    }

    // Validate root structure
    if (!config.is_object())
    {
        throw std::runtime_error("Invalid JSON: expected spacecraft object");
    }

    std::cout << "simcontrol[loadMissionDataFromJsonString]: Successfully parsed mission context config string"
              << std::endl;

    return jsonConfigReader::parseMissionContext(config);
}

void simcontrol::processCommands()
{
    ControlCommand activeCommand = inputArbiter_->chooseCommand();

    setTargetMainEngineThrust(activeCommand.mainEngine);
    setTargetRCSThrust(activeCommand.translation, EngineType::RCS_translation);
    setTargetRCSThrust(activeCommand.rotation, EngineType::RCS_rotation);
    setAttitudeKillRotation(activeCommand.killRotation);

}

void simcontrol::runAutopilot(const SpacecraftState& currentSpacecraftstate, const double& dt)
{
    // --- Autopilot Control ---
    if(currentSpacecraftstate == SpacecraftState::Operational)
    {
        // Autopilot is used for main engine of spacecraft with index number 0!
        double autoThrust = autopilot_->setAutoThrustInNewton(controller_.get(),
                                        spacecraftConfig_.engines_[0].maxThrust,
                                        landerSpacecraft->ENU_getVelocity().z(),
                                        landerSpacecraft->ENU_getPosition().z(),
                                        dt,
                                        landerSpacecraft->getTotalMass(),
                                        config_.moonGravity);
        double autoThrustNormalized = autopilot_->normalizAutoThrust(autoThrust, spacecraftConfig_.engines_[0].maxThrust);

        // Auto attitude control mechanism
        Eigen::Vector3d autoAttitudeRCSThrust = Eigen::Vector3d::Zero();

        if (inputArbiter_->isKillRotationActive())
        {
            attController_->deactivateStabilize();
            autoAttitudeRCSThrust = attController_->killRotation(
                landerSpacecraft->SBF_getAngularVelocity(),
                dt);
        }
        else if (inputArbiter_->isStabilizeActive())
        {
            autoAttitudeRCSThrust = attController_->stabilize(
                landerSpacecraft->IB_getOrientation(),
                landerSpacecraft->SBF_getAngularVelocity());
        }
        else
        {
            attController_->deactivateStabilize();
        }

        // Withdraw auto commands into autoCmd
        ControlCommand autoCmd{};
        autoCmd.mainEngine  = autoThrustNormalized;
        autoCmd.rotation    = autoAttitudeRCSThrust;

        receiveCommandFromAutopilot(autoCmd);
    }
    else if (currentSpacecraftstate == SpacecraftState::Landed)
    {
        ControlCommand cmd;
        cmd.mainEngine          = 0.0;
        cmd.autopilotActive     = false;
        receiveCommandFromAutopilot(cmd);
    }
}

//***********************************************************
//*************        Public                   ************
//***********************************************************

simcontrol::simcontrol(double t0) : initialTime(t0)
{
    autopilot_      = std::make_unique<AdaptiveDescentController>(spacecraftConfig_.safeVelocity);
    controller_     = std::make_unique<PD_Controller>();
    attController_  = std::make_unique<AttitudeController>();
}

simcontrol::~simcontrol()
{

}

void simcontrol::initialize(const std::string& jsonConfigStr)
{
    spacecraftConfig_   = loadSpacecraftFromJsonString(jsonConfigStr);

    missionContext_     = loadMissionDataFromJsonString(jsonConfigStr);

    buildSimulationEnvironment(initialTime);
}

void simcontrol::instanceLoggingAction()
{
    // Initialize logger once
    Logger::instance().init("/tmp/simulation.log");
}

void simcontrol::runSimulation(const double dt)
{
    Logger& logger = Logger::instance();

    try
    {
        logger.log("Simulation step started. dt = " + std::to_string(dt));

        // --- Autopilot Control ---
        runAutopilot(landerSpacecraft->getSpacecraftState(), dt);

        // Select active command and apply it
        processCommands();

        // Set console text
        landerSpacecraft->setConsoleText(autopilot_->getDescentMode());

        // --- Update spacecraft state (translation, velocity, etc.) ---
        landerSpacecraft->updateStep(dt);   ///< Updates simulation steps

        // --- Update Frames ---

        // --- Retrieve full simulation data ---
        simdata_ = landerSpacecraft->getFullSimulationData();

        // Preserve active attitude automation modes in telemetry.
        simdata_.killRotationActive = inputArbiter_->isKillRotationActive();
        simdata_.stabilizeActive    = inputArbiter_->isStabilizeActive();

        // --- Log results (adapt later to new state vector) ---
        /*
        logger.log("Step results send to UI - Pos: (" +
                   std::to_string(spacecraftData.pos.x) + ", " +
                   std::to_string(spacecraftData.pos.y) + ", " +
                   std::to_string(spacecraftData.pos.z) + "), Vel: (" +
                   std::to_string(spacecraftData.vel.x) + ", " +
                   std::to_string(spacecraftData.vel.y) + ", " +
                   std::to_string(spacecraftData.vel.z) + "), Acc: (" +
                   std::to_string(spacecraftData.acc.x) + ", " +
                   std::to_string(spacecraftData.acc.y) + ", " +
                   std::to_string(spacecraftData.acc.z) + "), Fuel: " +
                   std::to_string(spacecraftData.fuelMass)
                   );
        */
    }
    catch (const std::exception& e)
    {
        std::cerr << "[EXCEPTION] in runSimulation: " << e.what() << std::endl;
        logger.log(std::string("Exception in runSimulation: ") + e.what());
        throw; // rethrow
    }
    catch (...)
    {
        std::cerr << "[EXCEPTION] Unknown exception in runSimulation." << std::endl;
        logger.log("Unknown exception in runSimulation.");
        throw;
    }
}

simData simcontrol::getSimulationData() const
{
    return simdata_;
}

void simcontrol::receiveCommandFromFrontEnd(const ControlCommand& userCmd)
{
    inputArbiter_->receiveUserControlCommand(userCmd);
}

void simcontrol::receiveCommandFromAutopilot(const ControlCommand& autoCmd)
{
    inputArbiter_->receiveAutoControlCommand(autoCmd);
}

void simcontrol::setJsonConfigStr(const std::string &jsonConfigStr)
{
    jsonConfigString = jsonConfigStr;
}

void simcontrol::setTargetMainEngineThrust(const double& thrustPercent, const double& thrustInNewton)
{
    landerSpacecraft->setMainEngineThrust(thrustPercent);
}

// Function is going to get obsolet when RCS model is introduced

void simcontrol::setTargetRCSThrust(const Eigen::Vector3d &SBF_RCS_Command, const EngineType &engineType)
{
    landerSpacecraft->setTargetRCSThrust(SBF_RCS_Command, engineType);
}

void simcontrol::setAttitudeKillRotation(bool killRotation)
{

}

void simcontrol::setResetBoolean()
{
    resetRequested = true;
}

void simcontrol::setAutoPilotCommand(const double &autoThrust)
{
    receiveCommandFromAutopilot(cmd_);
}
