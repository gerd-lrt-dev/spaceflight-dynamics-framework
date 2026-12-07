#include "jsonConfigReader.h"
#include "Thrust/EngineType.h"

namespace nlohmann
{
template<>
struct adl_serializer<Eigen::Quaterniond>
{
    static void from_json(const json& j, Eigen::Quaterniond& q)
    {
        if (j.is_array())
        {
            if (j.size() != 4)
            {
                throw std::runtime_error("Quaternion array must contain exactly 4 elements.");
            }

            q = Eigen::Quaterniond(
                j[0].get<double>(),
                j[1].get<double>(),
                j[2].get<double>(),
                j[3].get<double>()
                );
        }
        else
        {
            q = Eigen::Quaterniond(
                j.at("w").get<double>(),
                j.at("x").get<double>(),
                j.at("y").get<double>(),
                j.at("z").get<double>()
                );
        }

        q.normalize();
    }
};
}

namespace nlohmann
{
template<>
struct adl_serializer<Eigen::Vector3d>
{
    static void from_json(const json& j, Eigen::Vector3d& v)
    {
        if (j.is_array())
        {
            if (j.size() != 3)
            {
                throw std::runtime_error("Vector3d array must contain exactly 3 elements.");
            }

            v = Eigen::Vector3d(
                j[0].get<double>(),
                j[1].get<double>(),
                j[2].get<double>()
                );
        }
        else
        {
            v = Eigen::Vector3d(
                j.at("x").get<double>(),
                j.at("y").get<double>(),
                j.at("z").get<double>()
                );
        }
    }
};
}

void from_json(const nlohmann::json& j, Eigen::Vector3d& v)
{
    if (j.is_array() && j.size() == 3) {
        v.x() = j[0].get<double>();
        v.y() = j[1].get<double>();
        v.z() = j[2].get<double>();
    } 
    else {
        v.x() = j.at("x").get<double>();
        v.y() = j.at("y").get<double>();
        v.z() = j.at("z").get<double>();
    }
}

void from_json(const nlohmann::json& j, Eigen::Quaterniond& q)
{
    if (j.is_array())
    {
        if (j.size() != 4)
        {
            throw std::runtime_error("Quaternion array must contain exactly 4 elements.");
        }

        q = Eigen::Quaterniond(
            j[0].get<double>(),
            j[1].get<double>(),
            j[2].get<double>(),
            j[3].get<double>()
            );
    }
    else
    {
        q = Eigen::Quaterniond(
            j.at("w").get<double>(),
            j.at("x").get<double>(),
            j.at("y").get<double>(),
            j.at("z").get<double>()
            );
    }
    q.normalize();
}

void to_json(nlohmann::json& j, const Eigen::Vector3d& v) {
    j = nlohmann::json{{"x", v.x()}, {"y", v.y()}, {"z", v.z()}};
}

// Loads json Config file and return nlohmann object
nlohmann::json jsonConfigReader::loadConfig(const std::string& filename) 
{
    std::ifstream file(filename);
    if (!file.is_open()) {
        throw std::runtime_error("Could not open config file: " + filename);
    }

    nlohmann::json j;
    file >> j;
    return j;
}

customSpacecraft jsonConfigReader::parseLander(const nlohmann::json& j)
{
    customSpacecraft lander;

    // -------------------------
    // Base lander properties
    // -------------------------
    j.at("emptyMass").get<double>() > 0.0 ? lander.emptyMass = j.at("emptyMass").get<double>() : lander.emptyMass = 1.0;
    j.at("fuelM").get<double>() >= 0.0 ? lander.fuelM = j.at("fuelM").get<double>() : lander.fuelM = 0.0;
    lander.centerOfMass = j.at("centerOfMass").get<Eigen::Vector3d>();

    lander.SBF_inertia = Eigen::Vector3d(j.at("Ixx").get<double>(), j.at("Iyy").get<double>(), j.at("Izz").get<double>()).asDiagonal();

    const auto& initialstate = j.at("initialState");

    // -------------------------------------------------------------------------
    // Validate initial-state frame selection
    // D31 currently supports only two consistent initialization modes:
    //   1. ENU position + ENU velocity
    //   2. MCI position + MCI velocity
    // Mixed frame combinations are intentionally not supported.
    // -------------------------------------------------------------------------

    const std::string positionFrame =
        initialstate.at("positionFrame").get<std::string>();

    const std::string velocityFrame =
        initialstate.at("velocityFrame").get<std::string>();

    if (positionFrame != velocityFrame)
    {
        throw std::runtime_error(
            "Unsupported initial state frame combination. "
            "Position and velocity must use the same frame."
            );
    }

    // -------------------------------------------------------------------------
    // Parse initial position in the selected configuration frame.
    // ENU states are resolved to MCI later during spacecraft initialization,
    // while MCI states can be assigned directly to the runtime state.
    // -------------------------------------------------------------------------

    if (positionFrame == "ENU")
    {
        lander.initialStateFrame_ = InitialStateFrame::ENU;

        const auto& ENU_InitialPosition =
            initialstate.at("ENU_InitialPosition");

        lander.ENU_initialState.position = Eigen::Vector3d{
            ENU_InitialPosition.at("east").get<double>(),
            ENU_InitialPosition.at("north").get<double>(),
            ENU_InitialPosition.at("up").get<double>()
        };
    }
    else if (positionFrame == "MCI")
    {
        lander.initialStateFrame_ = InitialStateFrame::MCI;

        lander.MCI_initialPos =
            initialstate.at("MCI_InitialPosition").get<Eigen::Vector3d>();
    }
    else
    {
        throw std::runtime_error(
            "Unsupported initial state position frame. "
            "Currently only ENU and MCI are supported."
            );
    }

    // -------------------------------------------------------------------------
    // Parse initial velocity in the same frame as the initial position.
    // Frame consistency has already been validated above.
    // -------------------------------------------------------------------------

    if (velocityFrame == "ENU")
    {
        const auto& ENU_InitialVelocity =
            initialstate.at("ENU_InitialVelocity");

        lander.ENU_initialState.velocity = Eigen::Vector3d{
            ENU_InitialVelocity.at("east").get<double>(),
            ENU_InitialVelocity.at("north").get<double>(),
            ENU_InitialVelocity.at("up").get<double>()
        };
    }
    else if (velocityFrame == "MCI")
    {
        lander.MCI_initialVelocity =
            initialstate.at("MCI_InitialVelocity").get<Eigen::Vector3d>();
    }
    else
    {
        throw std::runtime_error(
            "Unsupported initial state velocity frame. "
            "Currently only ENU and MCI are supported."
            );
    }


    lander.IB_initialRot            = initialstate.at("IB_InitialOrientation").get<Eigen::Quaterniond>();
    lander.SBF_initialCenterOfMass  = initialstate.at("SBF_InitialCenterOfMass").get<Eigen::Vector3d>();

    lander.structuralIntegrity = j.at("structuralIntegrity").get<double>();
    lander.safeVelocity        = j.at("safeVelocity").get<double>();

    // -------------------------
    // Main Engines
    // -------------------------
    const auto& engines = j.at("engines");
    for (const auto& e : engines)
    {
        if (e.at("type").get<std::string>() == "main")
        {
            EngineConfig engine;

            engine.Isp          = e.at("Isp").get<double>();
            engine.timeConstant = e.at("timeConstant").get<double>();
            engine.responseRate = e.at("responseRate").get<double>();
            engine.maxThrust    = e.at("maxThrust").get<double>();
            engine.direction    = e.at("direction").get<Eigen::Vector3d>();
            engine.position     = e.at("position").get<Eigen::Vector3d>();

            engine.id           = e.at("id").get<int>();
            engine.name         = e.at("name").get<std::string>();
            engine.type         = EngineType::MainEngine;
            engine.tankID       = e.at("tankID").get<int>();

            lander.engines_.push_back(engine);
        }
    }

    // -------------------------
    // RCS Engines
    // -------------------------
    const auto& rcsengines = j.at("engines");
    for (const auto& e : rcsengines)
    {
        if (e.at("type").get<std::string>() == "translation")
        {
            RCSEngineConfig RCS;

            RCS.id                  = e.at("id").get<int>();
            RCS.name                = e.at("name").get<std::string>();
            RCS.type                = EngineType::RCS_translation;
            RCS.axis                = e.at("axis").get<std::string>();
            RCS.tankID              = e.at("tankID").get<int>();

            RCS.Isp                 = e.at("Isp").get<double>();
            RCS.maxThrust           = e.at("maxThrust").get<double>();
            RCS.commandDelay        = e.at("commandDelay").get<double>();
            RCS.tauOn               = e.at("tauOn").get<double>();
            RCS.tauOff              = e.at("tauOff").get<double>();
            RCS.minimumPulseWidth   = e.at("minimumPulseWidth").get<double>();

            RCS.direction           = e.at("direction").get<Eigen::Vector3d>();
            RCS.position            = e.at("position").get<Eigen::Vector3d>();

            lander.RCSengines_.push_back(RCS);
        }
        else if (e.at("type").get<std::string>() == "attitude")
        {
            RCSEngineConfig RCS;

            RCS.id                  = e.at("id").get<int>();
            RCS.name                = e.at("name").get<std::string>();
            RCS.type                = EngineType::RCS_rotation;
            RCS.axis                = e.at("axis").get<std::string>();
            RCS.tankID              = e.at("tankID").get<int>();

            RCS.Isp                 = e.at("Isp").get<double>();
            RCS.maxThrust           = e.at("maxThrust").get<double>();
            RCS.commandDelay        = e.at("commandDelay").get<double>();
            RCS.tauOn               = e.at("tauOn").get<double>();
            RCS.tauOff              = e.at("tauOff").get<double>();
            RCS.minimumPulseWidth   = e.at("minimumPulseWidth").get<double>();

            RCS.direction           = e.at("direction").get<Eigen::Vector3d>();
            RCS.position            = e.at("position").get<Eigen::Vector3d>();

            lander.RCSengines_.push_back(RCS);
        }
    }

    // -------------------------
    // Tanks
    // -------------------------
    const auto& tanks = j.at("tanks");
    for (const auto& t : tanks)
    {
        FuelTank tank;

        tank.id             = t.at("id").get<int>();
        tank.name           = t.at("name").get<std::string>();
        tank.role           = t.at("role").get<std::string>();
        tank.mass           = t.at("fuelMass").get<double>();
        tank.capacity       = t.at("fuelMass").get<double>();

        lander.tanks_.push_back(tank);
    }

    return lander;
}

MissionContext jsonConfigReader::parseMissionContext(const nlohmann::json& j)
{
    // Build return struct
    MissionContext mission;

    // Initial State for mission context
    const auto& initialState = j.at("initialState");

    // Mission context

    const auto& missionJson = j.at("mission");
    const auto& landingSite = missionJson.at("landingSite");

    const std::string frame = landingSite.at("frame").get<std::string>();

    if (frame != "MSC")
    {
        throw std::runtime_error(
            "Unsupported landingSite frame: " + frame +
            ". Currently only MSC is supported.");
    }

    mission.MSC_LandingSite.latitude = landingSite.at("latitude").get<double>();

    mission.MSC_LandingSite.longitude = landingSite.at("longitude").get<double>();

    mission.MSC_LandingSite.altitude = landingSite.at("altitude").get<double>();

    return mission;
}


