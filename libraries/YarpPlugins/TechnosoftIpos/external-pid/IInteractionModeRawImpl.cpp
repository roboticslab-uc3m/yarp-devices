// -*- mode:C++; tab-width:4; c-basic-offset:4; indent-tabs-mode:nil -*-

#include "external-pid/TechnosoftIposExternal.hpp"

#include <yarp/os/LogStream.h>
#include <yarp/os/Vocab.h>

#include "LogComponent.hpp"

using namespace roboticslab;

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue TechnosoftIposExternal::getInteractionModeRaw(int axis, yarp::dev::InteractionModeEnum & mode)
{
    CHECK_JOINT(axis);
    mode = actualInteractionMode;
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue TechnosoftIposExternal::setInteractionModeRaw(int axis, yarp::dev::InteractionModeEnum mode)
{
    CHECK_JOINT(axis);

    if (mode == actualInteractionMode)
    {
        return yarp::dev::ReturnValue_ok;
    }

    switch (mode)
    {
    case yarp::dev::InteractionModeEnum::VOCAB_IM_STIFF:
    {
        std::lock_guard lock(pidMutex);
        activePid = &positionPid;
        break;
    }
    case yarp::dev::InteractionModeEnum::VOCAB_IM_COMPLIANT:
    {
        std::lock_guard lock(pidMutex);
        activePid = &impedancePid;
        break;
    }
    default:
        yCIError(IPOS, id()) << "Unsupported interaction mode" << yarp::os::Vocab32::decode(mode);
        return yarp::dev::ReturnValue_error_input_out_of_bounds;
    }

    actualInteractionMode = mode;
    return resetPidRaw(yarp::dev::PidControlTypeEnum::VOCAB_PIDTYPE_POSITION, 0);
}

// -----------------------------------------------------------------------------
