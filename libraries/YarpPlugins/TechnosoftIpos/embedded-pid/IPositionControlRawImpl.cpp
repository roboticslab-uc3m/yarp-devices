// -*- mode:C++; tab-width:4; c-basic-offset:4; indent-tabs-mode:nil -*-

#include "embedded-pid/TechnosoftIposEmbedded.hpp"

#include <cmath> // std::abs

#include <yarp/os/LogStream.h>

#include "CanUtils.hpp"
#include "LogComponent.hpp"

using namespace roboticslab;

// --------------------------------------------------------------------------------

yarp::dev::ReturnValue TechnosoftIposEmbedded::positionMoveRaw(int j, double ref)
{
    CHECK_JOINT(j);
    CHECK_MODE(VOCAB_CM_POSITION);

    return !can->driveStatus()->controlword()[8] // check halt bit
        && can->sdo()->download<std::int32_t>("Target position", degreesToInternalUnits(ref), 0x607A)
        // new setpoint (assume absolute target position)
        && can->driveStatus()->controlword(can->driveStatus()->controlword().set(4).reset(6))
        && (targetPosition = ref, true)
        ? yarp::dev::ReturnValue_ok : yarp::dev::ReturnValue_error_method_failed;
}

// --------------------------------------------------------------------------------

yarp::dev::ReturnValue TechnosoftIposEmbedded::relativeMoveRaw(int j, double delta)
{
    CHECK_JOINT(j);
    CHECK_MODE(VOCAB_CM_POSITION);

    return !can->driveStatus()->controlword()[8] // check halt bit
        && can->sdo()->download<std::int32_t>("Target position", degreesToInternalUnits(delta), 0x607A)
        // new setpoint (assume relative target position)
        && can->driveStatus()->controlword(can->driveStatus()->controlword().set(4).set(6))
        && (targetPosition = internalUnitsToDegrees(lastEncoderRead->queryPosition()) + delta, true)
        ? yarp::dev::ReturnValue_ok : yarp::dev::ReturnValue_error_method_failed;
}

// --------------------------------------------------------------------------------

yarp::dev::ReturnValue TechnosoftIposEmbedded::checkMotionDoneRaw(int j, bool & flag)
{
    CHECK_JOINT(j);
    flag = can->driveStatus()->getCurrentState() != DriveState::OPERATION_ENABLED || can->driveStatus()->statusword()[10];
    return yarp::dev::ReturnValue_ok;
}

// --------------------------------------------------------------------------------

yarp::dev::ReturnValue TechnosoftIposEmbedded::setTrajSpeedRaw(int j, double sp)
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
        yCIWarning(IPOS, id()) << "Reference speed exceeds maximum velocity, i.e." << maxVel.load() << "(will be clipped)";
        sp = maxVel;
    }

    double value = std::abs(degreesToInternalUnits(sp, 1));

    std::uint16_t dataInt;
    std::uint16_t dataFrac;
    CanUtils::encodeFixedPoint(value, &dataInt, &dataFrac);

    std::uint32_t data = (dataInt << 16) + dataFrac;

    return can->sdo()->download("Profile velocity", data, 0x6081) && (refSpeed = sp, true)
        ? yarp::dev::ReturnValue_ok : yarp::dev::ReturnValue_error_method_failed;
}

// --------------------------------------------------------------------------------

yarp::dev::ReturnValue TechnosoftIposEmbedded::setTrajAccelerationRaw(int j, double acc)
{
    CHECK_JOINT(j);

    if (acc <= 0.0)
    {
        yCIError(IPOS, id()) << "Illegal reference acceleration provided:" << acc;
        return yarp::dev::ReturnValue_error_input_out_of_bounds;
    }

    double value = std::abs(degreesToInternalUnits(acc, 2));

    std::uint16_t dataInt;
    std::uint16_t dataFrac;
    CanUtils::encodeFixedPoint(value, &dataInt, &dataFrac);

    std::uint32_t data = (dataInt << 16) + dataFrac;

    return can->sdo()->download("Profile acceleration", data, 0x6083) && (refAcceleration = acc, true)
        ? yarp::dev::ReturnValue_ok : yarp::dev::ReturnValue_error_method_failed;
}

// --------------------------------------------------------------------------------

yarp::dev::ReturnValue TechnosoftIposEmbedded::getTrajSpeedRaw(int j, double * ref)
{
    CHECK_JOINT(j);
    *ref = refSpeed;
    return yarp::dev::ReturnValue_ok;
}

// --------------------------------------------------------------------------------

yarp::dev::ReturnValue TechnosoftIposEmbedded::getTrajAccelerationRaw(int j, double * acc)
{
    CHECK_JOINT(j);
    *acc = refAcceleration;
    return yarp::dev::ReturnValue_ok;
}

// --------------------------------------------------------------------------------

yarp::dev::ReturnValue TechnosoftIposEmbedded::stopRaw(int j)
{
    CHECK_JOINT(j);

    if (enableCsv && actualControlMode == VOCAB_CM_VELOCITY)
    {
        // don't mess with the halt bit here so that it doesn't need to be reset by `velocityMode()` later
        commandBuffer.reset(0.0);
        return yarp::dev::ReturnValue_ok;
    }

    return (actualControlMode == VOCAB_CM_POSITION || actualControlMode == VOCAB_CM_VELOCITY)
        && can->driveStatus()->controlword(can->driveStatus()->controlword().set(8)) // halt
        ? yarp::dev::ReturnValue_ok : yarp::dev::ReturnValue_error_method_failed;
}

// --------------------------------------------------------------------------------

yarp::dev::ReturnValue TechnosoftIposEmbedded::getTargetPositionRaw(int joint, double * ref)
{
    CHECK_JOINT(joint);

    // target position is stored in 0x607A; using local variable to avoid frequent SDO requests
    // (yarpmotorgui calls this quite fast)
    *ref = targetPosition;
    return yarp::dev::ReturnValue_ok;
}

// --------------------------------------------------------------------------------
