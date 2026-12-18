// -*- mode:C++; tab-width:4; c-basic-offset:4; indent-tabs-mode:nil -*-

#include "LacqueyFetch.hpp"

#include <cstring>

#include <algorithm> // std::clamp

using namespace roboticslab;

//--------------------------------------------------------------------------------------

yarp::dev::ReturnValue LacqueyFetch::getNumberOfMotorsRaw(int * number)
{
    *number = 1;
    return yarp::dev::ReturnValue_ok;
}

//--------------------------------------------------------------------------------------

yarp::dev::ReturnValue LacqueyFetch::setRefDutyCycleRaw(int m, double ref)
{
    CHECK_JOINT(m);

    ref = std::clamp(ref, -100.0, 100.0);

    const std::size_t len = sizeof(refDutyCycles);
    std::uint8_t msgData[len];
    refDutyCycles = ref;
    std::memcpy(msgData, &refDutyCycles, len);

    return send(len, msgData) ? yarp::dev::ReturnValue_ok : yarp::dev::ReturnValue_error_method_failed;
}

//--------------------------------------------------------------------------------------

yarp::dev::ReturnValue LacqueyFetch::setRefDutyCyclesRaw(const double * refs)
{
    return setRefDutyCycleRaw(0, refs[0]);
}

//--------------------------------------------------------------------------------------

yarp::dev::ReturnValue LacqueyFetch::getRefDutyCycleRaw(int m, double * ref)
{
    CHECK_JOINT(m);
    *ref = refDutyCycles;
    return yarp::dev::ReturnValue_ok;
}

//--------------------------------------------------------------------------------------

yarp::dev::ReturnValue LacqueyFetch::getRefDutyCyclesRaw(double * refs)
{
    return getRefDutyCycleRaw(0, &refs[0]);
}

//--------------------------------------------------------------------------------------

yarp::dev::ReturnValue LacqueyFetch::getDutyCycleRaw(int m, double * val)
{
    CHECK_JOINT(m);
    return yarp::dev::ReturnValue_error_not_implemented_by_device;
}

//--------------------------------------------------------------------------------------

yarp::dev::ReturnValue LacqueyFetch::getDutyCyclesRaw(double * vals)
{
    return getDutyCycleRaw(0, &vals[0]);
}

//--------------------------------------------------------------------------------------
