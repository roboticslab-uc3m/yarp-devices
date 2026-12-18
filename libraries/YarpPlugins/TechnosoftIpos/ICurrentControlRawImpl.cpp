// -*- mode:C++; tab-width:4; c-basic-offset:4; indent-tabs-mode:nil -*-

#include "TechnosoftIposBase.hpp"

using namespace roboticslab;

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue TechnosoftIposBase::getCurrentRaw(int m, double * curr)
{
    CHECK_JOINT(m);
    std::int16_t temp = lastCurrentRead;
    *curr = internalUnitsToCurrent(temp);
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue TechnosoftIposBase::getCurrentRangeRaw(int m, double * min, double * max)
{
    CHECK_JOINT(m);

    return can->sdo()->upload<std::uint16_t>("Current limit", [this, min, max](auto data)
        { *max = internalUnitsToPeakCurrent(data);
          *min = -(*max); },
        0x207F)
        ? yarp::dev::ReturnValue_ok : yarp::dev::ReturnValue_error_method_failed;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue TechnosoftIposBase::setRefCurrentRaw(int m, double curr)
{
    CHECK_JOINT(m);
    CHECK_MODE(VOCAB_CM_CURRENT);

    const auto state = limitSwitchState.load();

    if (state == INACTIVE || (state == POSITIVE && curr <= 0.0) || (state == NEGATIVE && curr >= 0.0))
    {
        commandBuffer.accept(curr);
        return yarp::dev::ReturnValue_ok;
    }
    else
    {
        return yarp::dev::ReturnValue_error_method_failed;
    }
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue TechnosoftIposBase::getRefCurrentRaw(int m, double * curr)
{
    CHECK_JOINT(m);
    CHECK_MODE(VOCAB_CM_CURRENT);
    *curr = commandBuffer.getStoredCommand();
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------
