// -*- mode:C++; tab-width:4; c-basic-offset:4; indent-tabs-mode:nil -*-

#include "TechnosoftIposBase.hpp"

using namespace roboticslab;

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue TechnosoftIposBase::getNumberOfMotorEncodersRaw(int * num)
{
    std::size_t ax;
    auto ret = getAxes(ax);
    *num = static_cast<int>(ax);
    return ret;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue TechnosoftIposBase::resetMotorEncoderRaw(int m)
{
    CHECK_JOINT(m);
    return setMotorEncoderRaw(m, 0);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue TechnosoftIposBase::setMotorEncoderCountsPerRevolutionRaw(int m, double cpr)
{
    CHECK_JOINT(m);
    encoderPulses = cpr;
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue TechnosoftIposBase::getMotorEncoderCountsPerRevolutionRaw(int m, double * cpr)
{
    CHECK_JOINT(m);
    *cpr = encoderPulses;
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue TechnosoftIposBase::setMotorEncoderRaw(int m, double val)
{
    CHECK_JOINT(m);
    std::int32_t data = params.m_reverse ? -val : val;

    if (!can->sdo()->download("Set actual position", data, 0x2081))
    {
        return yarp::dev::ReturnValue_error_method_failed;
    }

    lastEncoderRead->reset(data);
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue TechnosoftIposBase::getMotorEncoderRaw(int m, double * v)
{
    CHECK_JOINT(m);
    std::int32_t temp = lastEncoderRead->queryPosition();
    *v = params.m_reverse ? -temp : temp;
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue TechnosoftIposBase::getMotorEncoderTimedRaw(int m, double * enc, double * stamp)
{
    CHECK_JOINT(m);
    std::int32_t temp =  lastEncoderRead->queryPosition();
    *enc = params.m_reverse ? -temp : temp;
    *stamp = lastEncoderRead->queryTime();
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue TechnosoftIposBase::getMotorEncoderSpeedRaw(int m, double * sp)
{
    CHECK_JOINT(m);
    double temp = lastEncoderRead->querySpeed();
    *sp = params.m_reverse ? -temp : temp;
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue TechnosoftIposBase::getMotorEncoderAccelerationRaw(int m, double * acc)
{
    CHECK_JOINT(m);
    double temp = lastEncoderRead->queryAcceleration();
    *acc = params.m_reverse ? -temp : temp;
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------
