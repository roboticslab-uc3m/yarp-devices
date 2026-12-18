// -*- mode:C++; tab-width:4; c-basic-offset:4; indent-tabs-mode:nil -*-

#include "CuiAbsolute.hpp"

#include <yarp/os/LogStream.h>
#include <yarp/os/Time.h>

#include "LogComponent.hpp"

using namespace roboticslab;

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CuiAbsolute::getAxes(std::size_t & ax)
{
    ax = 1;
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CuiAbsolute::resetEncoderRaw(int j)
{
    CHECK_JOINT(j);
    return setEncoderRaw(j, 0.0);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CuiAbsolute::resetEncodersRaw()
{
    return resetEncoderRaw(0);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CuiAbsolute::setEncoderRaw(int j, double val)
{
    CHECK_JOINT(j);
    yCIWarning(CUI, id()) << "setEncoderRaw() not supported";
    return yarp::dev::ReturnValue_error_not_implemented_by_device;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CuiAbsolute::setEncodersRaw(const double * vals)
{
    yCIWarning(CUI, id()) << "setEncodersRaw() not supported";
    return yarp::dev::ReturnValue_error_not_implemented_by_device;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CuiAbsolute::getEncoderRaw(int j, double * v)
{
    CHECK_JOINT(j);

    if (cuiMode == CuiMode::PULL)
    {
        encoder_t enc;

        if (!pollEncoderRead(&enc))
        {
            return yarp::dev::ReturnValue_error_method_failed;
        }

        *v = enc;
        return yarp::dev::ReturnValue_ok;
    }

    std::lock_guard lock(mutex);
    *v = encoder;
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CuiAbsolute::getEncodersRaw(double * encs)
{
    return getEncoderRaw(0, &encs[0]);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CuiAbsolute::getEncoderSpeedRaw(int j, double * sp)
{
    CHECK_JOINT(j);
    yCIWarning(CUI, id()) << "getEncoderSpeedRaw() not supported";
    return yarp::dev::ReturnValue_error_not_implemented_by_device;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CuiAbsolute::getEncoderSpeedsRaw(double * spds)
{
    yCIWarning(CUI, id()) << "getEncoderSpeedsRaw() not supported";
    return yarp::dev::ReturnValue_error_not_implemented_by_device;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CuiAbsolute::getEncoderAccelerationRaw(int j, double * spds)
{
    CHECK_JOINT(j);
    yCIWarning(CUI, id()) << "getEncoderAccelerationRaw() not supported";
    return yarp::dev::ReturnValue_error_not_implemented_by_device;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CuiAbsolute::getEncoderAccelerationsRaw(double * accs)
{
    yCIWarning(CUI, id()) << "getEncoderAccelerationsRaw() not supported";
    return yarp::dev::ReturnValue_error_not_implemented_by_device;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CuiAbsolute::getEncodersTimedRaw(double * encs, double * times)
{
    return getEncoderTimedRaw(0, &encs[0], &times[0]);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CuiAbsolute::getEncoderTimedRaw(int j, double * enc, double * time)
{
    CHECK_JOINT(j);

    if (cuiMode == CuiMode::PULL)
    {
        if (encoder_t v; pollEncoderRead(&v))
        {
            *enc = v;
            *time = yarp::os::Time::now();
            return yarp::dev::ReturnValue_ok;
        }
        else
        {
            return yarp::dev::ReturnValue_error_method_failed;
        }
    }

    std::lock_guard lock(mutex);
    *enc = encoder;
    *time = encoderTimestamp;
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------
