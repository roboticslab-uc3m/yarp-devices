// -*- mode:C++; tab-width:4; c-basic-offset:4; indent-tabs-mode:nil -*-

#include "CanBusBroker.hpp"

using namespace roboticslab;

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::setPosLimits(int axis, double min, double max)
{
    CHECK_JOINT(axis);
    return deviceMapper.mapSingleJoint(&yarp::dev::IControlLimitsRaw::setPosLimitsRaw, axis, min, max);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::getPosLimits(int axis, double * min, double * max)
{
    CHECK_JOINT(axis);
    return deviceMapper.mapSingleJoint(&yarp::dev::IControlLimitsRaw::getPosLimitsRaw, axis, min, max);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::setVelLimits(int axis, double min, double max)
{
    CHECK_JOINT(axis);
    return deviceMapper.mapSingleJoint(&yarp::dev::IControlLimitsRaw::setVelLimitsRaw, axis, min, max);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::getVelLimits(int axis, double * min, double * max)
{
    CHECK_JOINT(axis);
    return deviceMapper.mapSingleJoint(&yarp::dev::IControlLimitsRaw::getVelLimitsRaw, axis, min, max);
}

// -----------------------------------------------------------------------------
