// -*- mode:C++; tab-width:4; c-basic-offset:4; indent-tabs-mode:nil -*-

#include "CanBusBroker.hpp"

using namespace roboticslab;

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::getAxisName(int axis, std::string & name)
{
    CHECK_JOINT(axis);
    return deviceMapper.mapSingleJoint(&yarp::dev::IAxisInfoRaw::getAxisNameRaw, axis, name);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::getJointType(int axis, yarp::dev::JointTypeEnum & type)
{
    CHECK_JOINT(axis);
    return deviceMapper.mapSingleJoint(&yarp::dev::IAxisInfoRaw::getJointTypeRaw, axis, type);
}

// -----------------------------------------------------------------------------
