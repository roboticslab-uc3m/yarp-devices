// -*- mode:C++; tab-width:4; c-basic-offset:4; indent-tabs-mode:nil -*-

#include "EmulatedControlBoard.hpp"

#include <yarp/os/LogStream.h>

#include "LogComponent.hpp"

// ------------------- IControlLimits Related ------------------------------------

yarp::dev::ReturnValue EmulatedControlBoard::setPosLimits(int axis, double min, double max)
{
    CHECK_JOINT(axis);

    m_minLimits[axis] = min;
    m_maxLimits[axis] = max;

    yCDebug(ECB, "Range of axis %d set to: %f to %f", axis, min, max);

    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue EmulatedControlBoard::getPosLimits(int axis, double * min, double * max)
{
    CHECK_JOINT(axis);

    *min = m_minLimits[axis];
    *max = m_maxLimits[axis];

    yCDebug(ECB, "Range of axis %d read: %f to %f", axis, *min, *max);

    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue EmulatedControlBoard::setVelLimits(int axis, double min, double max)
{
    yCWarning(ECB, "setVelLimits() not implemented");
    return yarp::dev::ReturnValue_error_not_implemented_by_device;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue EmulatedControlBoard::getVelLimits(int axis, double * min, double * max)
{
    CHECK_JOINT(axis);

    // yarpmotorgui's defaults (partitem.cpp)
    *min = -100.0;
    *max = 100.0;

    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------
