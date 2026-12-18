// -*- mode:C++; tab-width:4; c-basic-offset:4; indent-tabs-mode:nil -*-

#include "external-pid/TechnosoftIposExternal.hpp"

#include <yarp/os/LogStream.h>

#include "LogComponent.hpp"

using namespace roboticslab;

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue TechnosoftIposExternal::getRemoteVariableRaw(std::string key, yarp::os::Bottle & val)
{
    val.addString(key);

    if (key == "enableCsv")
    {
        val.addInt32(enableCsv ? 1 : 0);
    }
    else
    {
        yCIError(IPOS, id()) << "Unsupported key:" << key;
        return yarp::dev::ReturnValue_error_input_out_of_bounds;
    }

    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue TechnosoftIposExternal::setRemoteVariableRaw(std::string key, const yarp::os::Bottle & val)
{
    if (key == "enableCsv")
    {
        auto requested = val.get(0).asBool();

        if (requested ^ enableCsv)
        {
            if (actualControlMode == VOCAB_CM_VELOCITY || requestedcontrolMode == VOCAB_CM_VELOCITY)
            {
                yCIError(IPOS, id()) << "Currently in vel mode, cannot change internal mode mapping right now";
                return yarp::dev::ReturnValue_error_not_ready;
            }

            enableCsv = requested;
            yCIInfo(IPOS, id()) << "CSV mode" << (requested ? "enabled" : "disabled");
        }
    }
    else
    {
        yCIError(IPOS, id()) << "Unsupported key:" << key;
        return yarp::dev::ReturnValue_error_input_out_of_bounds;
    }

    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue TechnosoftIposExternal::getRemoteVariablesListRaw(yarp::os::Bottle * listOfKeys)
{
    listOfKeys->clear();
    listOfKeys->addString("enableCsv");

    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------
