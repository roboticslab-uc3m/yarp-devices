// -*- mode:C++; tab-width:4; c-basic-offset:4; indent-tabs-mode:nil -*-

#include "CanBusBroker.hpp"

using namespace roboticslab;

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::getNumberOfMotorEncoders(int * num)
{
    std::size_t ax;
    auto ret = getAxes(ax);
    *num = static_cast<int>(ax);
    return ret;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::resetMotorEncoder(int m)
{
    CHECK_JOINT(m);
    return deviceMapper.mapSingleJoint(&yarp::dev::IMotorEncodersRaw::resetMotorEncoderRaw, m);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::resetMotorEncoders()
{
    return deviceMapper.mapAllJoints(&yarp::dev::IMotorEncodersRaw::resetMotorEncodersRaw);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::setMotorEncoderCountsPerRevolution(int m, double cpr)
{
    CHECK_JOINT(m);
    return deviceMapper.mapSingleJoint(&yarp::dev::IMotorEncodersRaw::setMotorEncoderCountsPerRevolutionRaw, m, cpr);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::getMotorEncoderCountsPerRevolution(int m, double * cpr)
{
    CHECK_JOINT(m);
    return deviceMapper.mapSingleJoint(&yarp::dev::IMotorEncodersRaw::getMotorEncoderCountsPerRevolutionRaw, m, cpr);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::setMotorEncoder(int m, double val)
{
    CHECK_JOINT(m);
    return deviceMapper.mapSingleJoint(&yarp::dev::IMotorEncodersRaw::setMotorEncoderRaw, m, val);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::setMotorEncoders(const double * vals)
{
    return deviceMapper.mapAllJoints(&yarp::dev::IMotorEncodersRaw::setMotorEncodersRaw, vals);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::getMotorEncoder(int m, double * v)
{
    CHECK_JOINT(m);
    return deviceMapper.mapSingleJoint(&yarp::dev::IMotorEncodersRaw::getMotorEncoderRaw, m, v);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::getMotorEncoders(double * encs)
{
    return deviceMapper.mapAllJoints(&yarp::dev::IMotorEncodersRaw::getMotorEncodersRaw, encs);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::getMotorEncoderTimed(int m, double * enc, double * stamp)
{
    CHECK_JOINT(m);
    return deviceMapper.mapSingleJoint(&yarp::dev::IMotorEncodersRaw::getMotorEncoderTimedRaw, m, enc, stamp);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::getMotorEncodersTimed(double * encs, double * stamps)
{
    return deviceMapper.mapAllJoints(&yarp::dev::IMotorEncodersRaw::getMotorEncodersTimedRaw, encs, stamps);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::getMotorEncoderSpeed(int m, double * sp)
{
    CHECK_JOINT(m);
    return deviceMapper.mapSingleJoint(&yarp::dev::IMotorEncodersRaw::getMotorEncoderSpeedRaw, m, sp);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::getMotorEncoderSpeeds(double *spds)
{
    return deviceMapper.mapAllJoints(&yarp::dev::IMotorEncodersRaw::getMotorEncoderSpeedsRaw, spds);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::getMotorEncoderAcceleration(int m, double * acc)
{
    CHECK_JOINT(m);
    return deviceMapper.mapSingleJoint(&yarp::dev::IMotorEncodersRaw::getMotorEncoderAccelerationRaw, m, acc);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::getMotorEncoderAccelerations(double * accs)
{
    return deviceMapper.mapAllJoints(&yarp::dev::IMotorEncodersRaw::getMotorEncoderAccelerationsRaw, accs);
}

// -----------------------------------------------------------------------------
