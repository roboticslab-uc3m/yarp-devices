// -*- mode:C++; tab-width:4; c-basic-offset:4; indent-tabs-mode:nil -*-

#include "EmulatedControlBoard.hpp"

#include <yarp/os/LogStream.h>

#include "LogComponent.hpp"

// ------------------ IVelocity Related ----------------------------------------

yarp::dev::ReturnValue EmulatedControlBoard::velocityMove(int j, double sp)
{
    CHECK_JOINT(j);

    if (controlMode != VOCAB_CM_VELOCITY)
    {
        yCError(ECB) << "will not velocityMove as not in velocityMode";
        return yarp::dev::ReturnValue_error_not_ready;
    }

    velRaw[j] = sp * m_velRawExposeds[j];
    jointStatus[j] = VELOCITY_MOVE;

    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue EmulatedControlBoard::velocityMove(const double * sp)
{
    bool ok = true;

    for (unsigned int i = 0; i < m_axes; i++)
    {
        ok &= velocityMove(i, sp[i]);
    }

    return ok ? yarp::dev::ReturnValue_ok : yarp::dev::ReturnValue_error_method_failed;
}

// ----------------------------------------------------------------------------

yarp::dev::ReturnValue EmulatedControlBoard::velocityMove(int n_joint, const int * joints, const double * spds)
{
    bool ok = true;

    for (int i = 0; i < n_joint; i++)
    {
        ok &= velocityMove(joints[i], spds[i]);
    }

    return ok ? yarp::dev::ReturnValue_ok : yarp::dev::ReturnValue_error_method_failed;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue EmulatedControlBoard::getTargetVelocity(int joint, double * vel)
{
    yCWarning(ECB) << "getRefVelocity() not implemented yet";
    return yarp::dev::ReturnValue_error_not_implemented_by_device;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue EmulatedControlBoard::getTargetVelocities(double * vels)
{
    yCWarning(ECB) << "getRefVelocities() not implemented yet";
    return yarp::dev::ReturnValue_error_not_implemented_by_device;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue EmulatedControlBoard::getTargetVelocities(int n_joint, const int * joints, double * vels)
{
    yCWarning(ECB) << "getRefVelocities() not implemented yet";
    return yarp::dev::ReturnValue_error_not_implemented_by_device;
}

// -----------------------------------------------------------------------------
