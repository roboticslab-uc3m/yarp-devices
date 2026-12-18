// -*- mode:C++; tab-width:4; c-basic-offset:4; indent-tabs-mode:nil -*-

#include "CanBusBroker.hpp"

using namespace roboticslab;

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::getNumberOfMotors(int * num)
{
    std::size_t ax;
    auto ret = getAxes(ax);
    *num = static_cast<int>(ax);
    return ret;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::getTemperature(int m, double * val)
{
    CHECK_JOINT(m);
    return deviceMapper.mapSingleJoint(&yarp::dev::IMotorRaw::getTemperatureRaw, m, val);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::getTemperatures(double * vals)
{
    return deviceMapper.mapAllJoints(&yarp::dev::IMotorRaw::getTemperaturesRaw, vals);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::getTemperatureLimit(int m, double * temp)
{
    CHECK_JOINT(m);
    return deviceMapper.mapSingleJoint(&yarp::dev::IMotorRaw::getTemperatureLimitRaw, m, temp);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::setTemperatureLimit(int m, double temp)
{
    CHECK_JOINT(m);
    return deviceMapper.mapSingleJoint(&yarp::dev::IMotorRaw::setTemperatureLimitRaw, m, temp);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::getGearboxRatio(int m, double * val)
{
    CHECK_JOINT(m);
    return deviceMapper.mapSingleJoint(&yarp::dev::IMotorRaw::getGearboxRatioRaw, m, val);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::setGearboxRatio(int m, double val)
{
    CHECK_JOINT(m);
    return deviceMapper.mapSingleJoint(&yarp::dev::IMotorRaw::setGearboxRatioRaw, m, val);
}

// -----------------------------------------------------------------------------
