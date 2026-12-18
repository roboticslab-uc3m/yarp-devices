// -*- mode:C++; tab-width:4; c-basic-offset:4; indent-tabs-mode:nil -*-

#include "TechnosoftIposBase.hpp"

#include <yarp/os/Log.h>

#include "LogComponent.hpp"

using namespace roboticslab;

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue TechnosoftIposBase::getNumberOfMotorsRaw(int * number)
{
    std::size_t ax;
    auto ret = getAxes(ax);
    *number = static_cast<int>(ax);
    return ret;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue TechnosoftIposBase::getTemperatureRaw(int m, double * val)
{
    yCIError(IPOS, id(), "getTemperatureRaw() not supported");
    return yarp::dev::ReturnValue_error_not_implemented_by_device;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue TechnosoftIposBase::getTemperaturesRaw(double * vals)
{
    yCIError(IPOS, id(), "getTemperaturesRaw() not supported");
    return yarp::dev::ReturnValue_error_not_implemented_by_device;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue TechnosoftIposBase::getTemperatureLimitRaw(int m, double * temp)
{
    yCIError(IPOS, id(), "getTemperatureLimitRaw() not supported");
    return yarp::dev::ReturnValue_error_not_implemented_by_device;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue TechnosoftIposBase::setTemperatureLimitRaw(int m, double temp)
{
    yCIError(IPOS, id(), "setTemperatureLimitRaw() not supported");
    return yarp::dev::ReturnValue_error_not_implemented_by_device;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue TechnosoftIposBase::getGearboxRatioRaw(int m, double * val)
{
    CHECK_JOINT(m);
    *val = tr;
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue TechnosoftIposBase::setGearboxRatioRaw(int m, double val)
{
    CHECK_JOINT(m);
    tr = val;
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------
