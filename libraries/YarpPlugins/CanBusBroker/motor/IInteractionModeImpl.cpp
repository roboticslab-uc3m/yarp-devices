// -*- mode:C++; tab-width:4; c-basic-offset:4; indent-tabs-mode:nil -*-

#include "CanBusBroker.hpp"

using namespace roboticslab;

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::getInteractionMode(int axis, yarp::dev::InteractionModeEnum & mode)
{
    CHECK_JOINT(axis);
    return deviceMapper.mapSingleJoint(&yarp::dev::IInteractionModeRaw::getInteractionModeRaw, axis, mode);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::getInteractionModes(std::vector<yarp::dev::InteractionModeEnum> & modes)
{
    return deviceMapper.mapAllJoints(&yarp::dev::IInteractionModeRaw::getInteractionModesRaw, modes);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::getInteractionModes(const std::vector<int> & joints, std::vector<yarp::dev::InteractionModeEnum> & modes)
{
    return deviceMapper.mapJointGroup(&yarp::dev::IInteractionModeRaw::getInteractionModesRaw, joints, modes);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::setInteractionMode(int axis, yarp::dev::InteractionModeEnum mode)
{
    CHECK_JOINT(axis);
    return deviceMapper.mapSingleJoint(&yarp::dev::IInteractionModeRaw::setInteractionModeRaw, axis, mode);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::setInteractionModes(const std::vector<yarp::dev::InteractionModeEnum> & modes)
{
    return deviceMapper.mapAllJoints(&yarp::dev::IInteractionModeRaw::setInteractionModesRaw, modes);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::setInteractionModes(const std::vector<int> & joints, const std::vector<yarp::dev::InteractionModeEnum> & modes)
{
    return deviceMapper.mapJointGroup(&yarp::dev::IInteractionModeRaw::setInteractionModesRaw, joints, modes);
}

// -----------------------------------------------------------------------------
