// -*- mode:C++; tab-width:4; c-basic-offset:4; indent-tabs-mode:nil -*-

#include "TechnosoftIposBase.hpp"

using namespace roboticslab;

// --------------------------------------------------------------------------------

yarp::dev::ReturnValue TechnosoftIposBase::getAxes(std::size_t & ax)
{
    ax = 1;
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------------

yarp::dev::ReturnValue TechnosoftIposBase::resetEncoderRaw(int j)
{
    CHECK_JOINT(j);
    return setEncoderRaw(j, 0.0);
}

// -----------------------------------------------------------------------------------

yarp::dev::ReturnValue TechnosoftIposBase::setEncoderRaw(int j, double val)
{
    CHECK_JOINT(j);
    std::int32_t data = degreesToInternalUnits(val);

    if (!can->sdo()->download("Set actual position", data, 0x2081))
    {
        return yarp::dev::ReturnValue_error_method_failed;
    }

    lastEncoderRead->reset(data);
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------------

yarp::dev::ReturnValue TechnosoftIposBase::getEncoderRaw(int j, double * v)
{
    CHECK_JOINT(j);
    std::int32_t temp = lastEncoderRead->queryPosition();
    *v = internalUnitsToDegrees(temp);
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------------

yarp::dev::ReturnValue TechnosoftIposBase::getEncoderSpeedRaw(int j, double * sp)
{
    CHECK_JOINT(j);
    double temp = lastEncoderRead->querySpeed();
    *sp = internalUnitsToDegrees(temp, 1);
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------------

yarp::dev::ReturnValue TechnosoftIposBase::getEncoderAccelerationRaw(int j, double * acc)
{
    CHECK_JOINT(j);
    double temp = lastEncoderRead->queryAcceleration();
    *acc = internalUnitsToDegrees(temp, 2);
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------------

yarp::dev::ReturnValue TechnosoftIposBase::getEncoderTimedRaw(int j, double * enc, double * time)
{
    CHECK_JOINT(j);
    std::int32_t temp = lastEncoderRead->queryPosition();
    *enc = internalUnitsToDegrees(temp);
    *time = lastEncoderRead->queryTime();
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------------
