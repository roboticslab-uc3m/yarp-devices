// -*- mode:C++; tab-width:4; c-basic-offset:4; indent-tabs-mode:nil -*-

#include "CanBusBroker.hpp"

using namespace roboticslab;

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::getAvailableControlModes(int j, std::vector<yarp::dev::SelectableControlModeEnum> & avail)
{
    CHECK_JOINT(j);
    return deviceMapper.mapSingleJoint(&yarp::dev::IControlModeRaw::getAvailableControlModesRaw, j, avail);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::getControlMode(int j, yarp::dev::ControlModeEnum & mode)
{
    CHECK_JOINT(j);
    return deviceMapper.mapSingleJoint(&yarp::dev::IControlModeRaw::getControlModeRaw, j, mode);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::getControlModes(std::vector<yarp::dev::ControlModeEnum> & modes)
{
    return deviceMapper.mapAllJoints(&yarp::dev::IControlModeRaw::getControlModesRaw, modes);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::getControlModes(const std::vector<int> & joints, std::vector<yarp::dev::ControlModeEnum> & modes)
{
    return deviceMapper.mapJointGroup(&yarp::dev::IControlModeRaw::getControlModesRaw, joints, modes);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::setControlMode(int j, yarp::dev::SelectableControlModeEnum mode)
{
    CHECK_JOINT(j);
    return deviceMapper.mapSingleJoint(&yarp::dev::IControlModeRaw::setControlModeRaw, j, mode);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::setControlModes(const std::vector<yarp::dev::SelectableControlModeEnum> & modes)
{
    return deviceMapper.mapAllJoints(&yarp::dev::IControlModeRaw::setControlModesRaw, modes);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::setControlModes(const std::vector<int> & joints, const std::vector<yarp::dev::SelectableControlModeEnum> & modes)
{
    return deviceMapper.mapJointGroup(&yarp::dev::IControlModeRaw::setControlModesRaw, joints, modes);
}

// -----------------------------------------------------------------------------
