// -*- mode:C++; tab-width:4; c-basic-offset:4; indent-tabs-mode:nil -*-

#include "TextilesHand.hpp"

#include <yarp/os/LogStream.h>

#include "LogComponent.hpp"

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue TextilesHand::getAvailableControlModes(int j, std::vector<yarp::dev::SelectableControlModeEnum> & avail)
{
    if (j != 0) return yarp::dev::ReturnValue_error_input_out_of_bounds;
    avail.clear();
    avail.push_back(yarp::dev::SelectableControlModeEnum::VOCAB_CM_POSITION_DIRECT);
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue TextilesHand::getControlMode(int j, yarp::dev::ControlModeEnum & mode)
{
    if (j != 0) return yarp::dev::ReturnValue_error_input_out_of_bounds;
    mode = yarp::dev::ControlModeEnum::VOCAB_CM_POSITION_DIRECT;
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue TextilesHand::getControlModes(std::vector<yarp::dev::ControlModeEnum> & modes)
{
    return getControlMode(0, modes[0]);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue TextilesHand::getControlModes(const std::vector<int> & joints, std::vector<yarp::dev::ControlModeEnum> & modes)
{
    return getControlMode(joints[0], modes[0]);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue TextilesHand::setControlMode(int j, yarp::dev::SelectableControlModeEnum mode)
{
    yCWarning(TXT) << "setControlMode() not supported";
    return yarp::dev::ReturnValue_error_not_implemented_by_device;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue TextilesHand::setControlModes(const std::vector<yarp::dev::SelectableControlModeEnum> & modes)
{
    yCWarning(TXT) << "setControlModes() not supported";
    return yarp::dev::ReturnValue_error_not_implemented_by_device;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue TextilesHand::setControlModes(const std::vector<int> & joints, const std::vector<yarp::dev::SelectableControlModeEnum> & modes)
{
    yCWarning(TXT) << "setControlModes() not supported";
    return yarp::dev::ReturnValue_error_not_implemented_by_device;
}

// -----------------------------------------------------------------------------
