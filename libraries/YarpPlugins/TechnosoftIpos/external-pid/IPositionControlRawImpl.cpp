// -*- mode:C++; tab-width:4; c-basic-offset:4; indent-tabs-mode:nil -*-

#include "external-pid/TechnosoftIposExternal.hpp"

#include <yarp/os/LogStream.h>
#include <yarp/os/SystemClock.h>

#include "LogComponent.hpp"

using namespace roboticslab;

// --------------------------------------------------------------------------------

yarp::dev::ReturnValue TechnosoftIposExternal::positionMoveRaw(int j, double ref)
{
    CHECK_JOINT(j);
    CHECK_MODE(VOCAB_CM_POSITION);

    const auto state = limitSwitchState.load();

    if (state == INACTIVE || state == POSITIVE && ref <= max || state == NEGATIVE && ref >= min)
    {
        trajectory.setTargetPosition(yarp::os::SystemClock::nowSystem(),
                                     trajectory.queryPosition(), trajectory.queryVelocity(),
                                     ref, refSpeed, refAcceleration);

        return yarp::dev::ReturnValue_ok;
    }
    else
    {
        return yarp::dev::ReturnValue_error_method_failed;
    }
}

// --------------------------------------------------------------------------------

yarp::dev::ReturnValue TechnosoftIposExternal::relativeMoveRaw(int j, double delta)
{
    CHECK_JOINT(j);
    CHECK_MODE(VOCAB_CM_POSITION);

    const auto state = limitSwitchState.load();

    if (state == INACTIVE || state == POSITIVE && delta <= 0.0 || state == NEGATIVE && delta >= 0.0)
    {
        trajectory.setTargetPosition(yarp::os::SystemClock::nowSystem(),
                                     trajectory.queryPosition(), trajectory.queryVelocity(),
                                     trajectory.queryPosition() + delta, refSpeed, refAcceleration);

        return yarp::dev::ReturnValue_ok;
    }
    else
    {
        return yarp::dev::ReturnValue_error_method_failed;
    }
}

// --------------------------------------------------------------------------------

yarp::dev::ReturnValue TechnosoftIposExternal::checkMotionDoneRaw(int j, bool & flag)
{
    CHECK_JOINT(j);
    flag = !trajectory.isActive();
    return yarp::dev::ReturnValue_ok;
}

// --------------------------------------------------------------------------------

yarp::dev::ReturnValue TechnosoftIposExternal::setTrajSpeedRaw(int j, double sp)
{
    CHECK_JOINT(j);

    if (sp < 0.0)
    {
        yCIError(IPOS, id()) << "Illegal reference speed provided:" << sp;
        return yarp::dev::ReturnValue_error_input_out_of_bounds;
    }
    else if (sp == 0.0)
    {
        yCIWarning(IPOS, id()) << "Reference speed is zero, i.e. no motion will be performed";
    }
    else if (sp > maxVel)
    {
        yCIWarning(IPOS, id()) << "Reference speed exceeds maximum velocity:" << sp << ">" << maxVel.load() << "(will be clipped)";
        sp = maxVel;
    }

    if (trajectory.isActive())
    {
        trajectory.setTargetPosition(yarp::os::SystemClock::nowSystem(),
                                     trajectory.queryPosition(), trajectory.queryVelocity(),
                                     trajectory.getTargetPosition(), sp, refAcceleration);
    }

    refSpeed = sp;
    return yarp::dev::ReturnValue_ok;
}

// --------------------------------------------------------------------------------

yarp::dev::ReturnValue TechnosoftIposExternal::setTrajAccelerationRaw(int j, double acc)
{
    CHECK_JOINT(j);

    if (acc <= 0.0)
    {
        yCIError(IPOS, id()) << "Illegal reference acceleration provided:" << acc;
        return yarp::dev::ReturnValue_error_input_out_of_bounds;
    }

    if (trajectory.isActive())
    {
        trajectory.setTargetPosition(yarp::os::SystemClock::nowSystem(),
                                     trajectory.queryPosition(), trajectory.queryVelocity(),
                                     trajectory.getTargetPosition(), refSpeed, acc);
    }

    refAcceleration = acc;
    return yarp::dev::ReturnValue_ok;
}

// --------------------------------------------------------------------------------

yarp::dev::ReturnValue TechnosoftIposExternal::getTrajSpeedRaw(int j, double * ref)
{
    CHECK_JOINT(j);
    *ref = refSpeed;
    return yarp::dev::ReturnValue_ok;
}

// --------------------------------------------------------------------------------

yarp::dev::ReturnValue TechnosoftIposExternal::getTrajAccelerationRaw(int j, double * acc)
{
    CHECK_JOINT(j);
    *acc = refAcceleration;
    return yarp::dev::ReturnValue_ok;
}

// --------------------------------------------------------------------------------

yarp::dev::ReturnValue TechnosoftIposExternal::stopRaw(int j)
{
    CHECK_JOINT(j);

    if (actualControlMode != VOCAB_CM_POSITION && actualControlMode != VOCAB_CM_VELOCITY)
    {
        return yarp::dev::ReturnValue_error_not_ready;
    }

    if (actualControlMode == VOCAB_CM_VELOCITY && enableCsv)
    {
        commandBuffer.accept(0.0);
    }
    else if (trajectory.isActive())
    {
        trajectory.setTargetVelocity(yarp::os::SystemClock::nowSystem(),
                                     trajectory.queryPosition(), trajectory.queryVelocity(),
                                     0.0, refAcceleration);
    }

    return yarp::dev::ReturnValue_ok;
}

// --------------------------------------------------------------------------------

yarp::dev::ReturnValue TechnosoftIposExternal::getTargetPositionRaw(int joint, double * ref)
{
    CHECK_JOINT(joint);
    *ref = trajectory.getTargetPosition();
    return yarp::dev::ReturnValue_ok;
}

// --------------------------------------------------------------------------------
