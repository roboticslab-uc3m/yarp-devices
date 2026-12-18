// -*- mode:C++; tab-width:4; c-basic-offset:4; indent-tabs-mode:nil -*-

#include "EmulatedControlBoard.hpp"

#include <algorithm> // std::find

#include <yarp/os/LogStream.h>
#include <yarp/os/Vocab.h>

#include "LogComponent.hpp"

// ------------------- IControlMode Related ------------------------------------

yarp::dev::ReturnValue EmulatedControlBoard::getAvailableControlModes(int j, std::vector<yarp::dev::SelectableControlModeEnum> & avail)
{
    CHECK_JOINT(j);

    avail = {
        yarp::dev::SelectableControlModeEnum::VOCAB_CM_POSITION,
        yarp::dev::SelectableControlModeEnum::VOCAB_CM_VELOCITY,
        yarp::dev::SelectableControlModeEnum::VOCAB_CM_POSITION_DIRECT
    };

    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue EmulatedControlBoard::getControlMode(int j, yarp::dev::ControlModeEnum & mode)
{
    CHECK_JOINT(j);
    mode = static_cast<yarp::dev::ControlModeEnum>(controlMode);
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue EmulatedControlBoard::getControlModes(std::vector<yarp::dev::ControlModeEnum> & modes)
{
    bool ok = true;

    modes.resize(m_axes);

    for (unsigned int i = 0; i < m_axes; i++)
    {
        ok &= getControlMode(i, modes[i]);
    }

    return ok ? yarp::dev::ReturnValue_ok : yarp::dev::ReturnValue_error_method_failed;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue EmulatedControlBoard::getControlModes(const std::vector<int> & joints, std::vector<yarp::dev::ControlModeEnum> & modes)
{
    bool ok = true;

    modes.resize(joints.size());

    for (size_t i = 0; i < joints.size(); i++)
    {
        ok &= getControlMode(joints[i], modes[i]);
    }

    return ok ? yarp::dev::ReturnValue_ok : yarp::dev::ReturnValue_error_method_failed;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue EmulatedControlBoard::setControlMode(int j, yarp::dev::SelectableControlModeEnum mode)
{
    CHECK_JOINT(j);

    std::vector<yarp::dev::SelectableControlModeEnum> availableModes;
    getAvailableControlModes(j, availableModes);

    if (std::find(availableModes.begin(), availableModes.end(), mode) == availableModes.end())
    {
        yCError(ECB) << "Requested control mode not available for joint:" << j;
        return yarp::dev::ReturnValue_error_method_failed;
    }

    if (!stop(j))
    {
        yCError(ECB) << "Failed to stop joint before changing control mode:" << j;
        return yarp::dev::ReturnValue_error_method_failed;
    }

    controlMode = static_cast<yarp::conf::vocab32_t>(mode);
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue EmulatedControlBoard::setControlModes(const std::vector<yarp::dev::SelectableControlModeEnum> & modes)
{
    bool ok = true;

    for (unsigned int i = 0; i < m_axes; i++)
    {
        ok &= setControlMode(i, modes[i]);
    }

    return ok ? yarp::dev::ReturnValue_ok : yarp::dev::ReturnValue_error_method_failed;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue EmulatedControlBoard::setControlModes(const std::vector<int> & joints, const std::vector<yarp::dev::SelectableControlModeEnum> & modes)
{
    bool ok = true;

    for (int j = 0; j < joints.size(); j++)
    {
        ok &= setControlMode(joints[j], modes[j]);
    }

    return ok ? yarp::dev::ReturnValue_ok : yarp::dev::ReturnValue_error_method_failed;
}

// -----------------------------------------------------------------------------
