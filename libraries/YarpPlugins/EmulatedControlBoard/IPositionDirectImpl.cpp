// -*- mode:C++; tab-width:4; c-basic-offset:4; indent-tabs-mode:nil -*-

#include "EmulatedControlBoard.hpp"

#include <yarp/os/LogStream.h>

#include "LogComponent.hpp"

// ------------------- IPositionDirect Related --------------------------------

yarp::dev::ReturnValue EmulatedControlBoard::setPosition(int j, double ref)
{
    CHECK_JOINT(j);

    if (controlMode != VOCAB_CM_POSITION_DIRECT)
    {
        yCError(ECB) << "will not setPosition() as not in positionDirectMode";
        return yarp::dev::ReturnValue_error_not_ready;
    }

    targetExposed[j] = ref;
    encRaw[j] = ref * m_encRawExposeds[j];

    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue EmulatedControlBoard::setPositions(const double * refs)
{
    bool ok = true;

    for (int j = 0; j < m_axes; j++)
    {
        ok &= setPosition(j, refs[j]);
    }

    return ok ? yarp::dev::ReturnValue_ok : yarp::dev::ReturnValue_error_method_failed;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue EmulatedControlBoard::setPositions(int n_joint, const int * joints, const double * refs)
{
    bool ok = true;

    for (int i = 0; i < n_joint; i++)
    {
        ok &= setPosition(joints[i], refs[i]);
    }

    return ok ? yarp::dev::ReturnValue_ok : yarp::dev::ReturnValue_error_method_failed;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue EmulatedControlBoard::getRefPosition(int joint, double * ref)
{
    CHECK_JOINT(joint);

    if (controlMode != VOCAB_CM_POSITION_DIRECT)
    {
        yCError(ECB) << "will not getRefPosition() as not in positionDirectMode";
        return yarp::dev::ReturnValue_error_not_ready;
    }

    *ref = targetExposed[joint];

    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue EmulatedControlBoard::getRefPositions(double * refs)
{
    bool ok = true;

    for (int j = 0; j < m_axes; j++)
    {
        ok &= getRefPosition(j, &refs[j]);
    }

    return ok ? yarp::dev::ReturnValue_ok : yarp::dev::ReturnValue_error_method_failed;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue EmulatedControlBoard::getRefPositions(int n_joint, const int * joints, double * refs)
{
    bool ok = true;

    for (int i = 0; i < n_joint; i++)
    {
        ok &= getRefPosition(joints[i], &refs[i]);
    }

    return ok ? yarp::dev::ReturnValue_ok : yarp::dev::ReturnValue_error_method_failed;
}

// -----------------------------------------------------------------------------
