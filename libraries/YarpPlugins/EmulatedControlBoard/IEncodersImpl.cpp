// -*- mode:C++; tab-width:4; c-basic-offset:4; indent-tabs-mode:nil -*-

#include "EmulatedControlBoard.hpp"

#include <yarp/os/LogStream.h>

#include "LogComponent.hpp"

// ------------------ IEncoders Related -----------------------------------------

yarp::dev::ReturnValue EmulatedControlBoard::resetEncoder(int j)
{
    CHECK_JOINT(j);
    return setEncoder(j, 0.0);
  }

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue EmulatedControlBoard::resetEncoders()
{
    bool ok = true;

    for (unsigned int i = 0; i < m_axes; i++)
    {
        ok &= resetEncoder(i);
    }

    return ok ? yarp::dev::ReturnValue_ok : yarp::dev::ReturnValue_error_method_failed;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue EmulatedControlBoard::setEncoder(int j, double val)
{
    CHECK_JOINT(j);
    setEncRaw(j, val * m_encRawExposeds[j]);
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue EmulatedControlBoard::setEncoders(const double * vals)
{
    std::vector<double> v(m_axes);

    for (unsigned int i = 0; i < m_axes; i++)
    {
        v[i] = vals[i] * m_encRawExposeds[i];
    }

    setEncsRaw(v);
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue EmulatedControlBoard::getEncoder(int j, double * v)
{
    CHECK_JOINT(j);
    *v = getEncExposed(j);
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue EmulatedControlBoard::getEncoders(double * encs)
{
    std::vector<double> v = getEncsExposed();

    for (unsigned int i = 0; i < m_axes; i++)
    {
        encs[i] = v[i];
    }

    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue EmulatedControlBoard::getEncoderSpeed(int j, double * sp)
{
    CHECK_JOINT(j);

    // Make it easy, give the current reference speed.
    *sp = velRaw[j] / m_velRawExposeds[j];  // begins to look like we should use semaphores.
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue EmulatedControlBoard::getEncoderSpeeds(double * spds)
{
    bool ok = true;

    for (unsigned int i = 0; i < m_axes; i++)
    {
        ok &= getEncoderSpeed(i, &spds[i]);
    }

    return ok ? yarp::dev::ReturnValue_ok : yarp::dev::ReturnValue_error_method_failed;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue EmulatedControlBoard::getEncoderAcceleration(int j, double * spds)
{
    return yarp::dev::ReturnValue_error_not_implemented_by_device;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue EmulatedControlBoard::getEncoderAccelerations(double * accs)
{
    return yarp::dev::ReturnValue_error_not_implemented_by_device;
}

// ------------------ IEncodersTimed Related -----------------------------------------

yarp::dev::ReturnValue EmulatedControlBoard::getEncodersTimed(double * encs, double * time)
{
    bool ok = true;

    for (unsigned int i = 0; i < m_axes; i++)
    {
        ok &= getEncoderTimed(i, &encs[i], &time[i]);
    }

    return ok ? yarp::dev::ReturnValue_ok : yarp::dev::ReturnValue_error_method_failed;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue EmulatedControlBoard::getEncoderTimed(int j, double * encs, double * time)
{
    auto ret = getEncoder(j, encs);
    *time = yarp::os::Time::now();

    return ret;
}

// -----------------------------------------------------------------------------
