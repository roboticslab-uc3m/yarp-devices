// -*- mode:C++; tab-width:4; c-basic-offset:4; indent-tabs-mode:nil -*-

#include "TechnosoftIposBase.hpp"

using namespace roboticslab;

// -------------------------------------------------------------------------------------

yarp::dev::ReturnValue TechnosoftIposBase::getRefTorqueRaw(int j, double * t)
{
    CHECK_JOINT(j);
    CHECK_MODE(VOCAB_CM_TORQUE);
    *t = commandBuffer.getStoredCommand();
    return yarp::dev::ReturnValue_ok;
}

// -------------------------------------------------------------------------------------

yarp::dev::ReturnValue TechnosoftIposBase::setRefTorqueRaw(int j, double t)
{
    CHECK_JOINT(j);
    CHECK_MODE(VOCAB_CM_TORQUE);

    const auto state = limitSwitchState.load();

    if (state == INACTIVE || (state == POSITIVE && t <= 0.0) || (state == NEGATIVE && t >= 0.0))
    {
        commandBuffer.accept(t);
        return yarp::dev::ReturnValue_ok;
    }
    else
    {
        return yarp::dev::ReturnValue_error_method_failed;
    }
}

// -------------------------------------------------------------------------------------

yarp::dev::ReturnValue TechnosoftIposBase::getTorqueRaw(int j, double * t)
{
    CHECK_JOINT(j);
    std::int16_t temp = lastCurrentRead;
    double curr = internalUnitsToCurrent(temp);
    *t = currentToTorque(curr);
    return yarp::dev::ReturnValue_ok;
}

// -------------------------------------------------------------------------------------

yarp::dev::ReturnValue TechnosoftIposBase::getTorqueRangeRaw(int j, double * min, double * max)
{
    CHECK_JOINT(j);

    return can->sdo()->upload<std::uint16_t>("Current limit", [this, min, max](auto data)
        { double temp = internalUnitsToPeakCurrent(data);
          *max = currentToTorque(temp);
          *min = -(*max); },
        0x207F)
        ? yarp::dev::ReturnValue_ok : yarp::dev::ReturnValue_error_method_failed;
}

// -------------------------------------------------------------------------------------

yarp::dev::ReturnValue TechnosoftIposBase::getMotorTorqueParamsRaw(int j, yarp::dev::MotorTorqueParameters * params)
{
    CHECK_JOINT(j);

    params->bemf = 0.0;
    params->bemf_scale = 0.0;
    params->ktau = k;
    params->ktau_scale = 0.0;
    params->viscousPos = 0.0;
    params->viscousNeg = 0.0;
    params->coulombPos = 0.0;
    params->coulombNeg = 0.0;
    params->velocityThres = 0.0;

    return yarp::dev::ReturnValue_ok;
}

// -------------------------------------------------------------------------------------

yarp::dev::ReturnValue TechnosoftIposBase::setMotorTorqueParamsRaw(int j, const yarp::dev::MotorTorqueParameters params)
{
    CHECK_JOINT(j);
    k = params.ktau;
    return yarp::dev::ReturnValue_ok;
}

// -------------------------------------------------------------------------------------
