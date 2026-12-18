// -*- mode:C++; tab-width:4; c-basic-offset:4; indent-tabs-mode:nil -*-

#include "LacqueyFetch.hpp"

#include <yarp/os/LogStream.h>

#include "LogComponent.hpp"

using namespace roboticslab;

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue LacqueyFetch::getAvailableControlModesRaw(int j, std::vector<yarp::dev::SelectableControlModeEnum> & avail)
{
    CHECK_JOINT(j);
    avail = {yarp::dev::SelectableControlModeEnum::VOCAB_CM_PWM};
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue LacqueyFetch::getControlModeRaw(int j, yarp::dev::ControlModeEnum & mode)
{
    CHECK_JOINT(j);
    mode = yarp::dev::ControlModeEnum::VOCAB_CM_PWM;
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue LacqueyFetch::getControlModesRaw(std::vector<yarp::dev::ControlModeEnum> & modes)
{
    return getControlModeRaw(0, modes[0]);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue LacqueyFetch::getControlModesRaw(const std::vector<int> & joints, std::vector<yarp::dev::ControlModeEnum> & modes)
{
    return getControlModeRaw(joints[0], modes[0]);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue LacqueyFetch::setControlModeRaw(int j, yarp::dev::SelectableControlModeEnum mode)
{
    CHECK_JOINT(j);
    yCIWarning(LCQ, id()) << "setControlModeRaw() not supported";
    return yarp::dev::ReturnValue_error_not_implemented_by_device;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue LacqueyFetch::setControlModesRaw(const std::vector<yarp::dev::SelectableControlModeEnum> & modes)
{
    yCIWarning(LCQ, id()) << "setControlModesRaw() not supported";
    return yarp::dev::ReturnValue_error_not_implemented_by_device;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue LacqueyFetch::setControlModesRaw(const std::vector<int> & joints, const std::vector<yarp::dev::SelectableControlModeEnum> & modes)
{
    yCIWarning(LCQ, id()) << "setControlModesRaw() not supported";
    return yarp::dev::ReturnValue_error_not_implemented_by_device;
}

// -----------------------------------------------------------------------------
