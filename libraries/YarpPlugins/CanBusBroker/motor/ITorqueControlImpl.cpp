// -*- mode:C++; tab-width:4; c-basic-offset:4; indent-tabs-mode:nil -*-

#include "CanBusBroker.hpp"

using namespace roboticslab;

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::getRefTorque(int j, double * t)
{
    CHECK_JOINT(j);
    return deviceMapper.mapSingleJoint(&yarp::dev::ITorqueControlRaw::getRefTorqueRaw, j, t);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::getRefTorques(double * t)
{
    return deviceMapper.mapAllJoints(&yarp::dev::ITorqueControlRaw::getRefTorquesRaw, t);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::setRefTorque(int j, double t)
{
    CHECK_JOINT(j);
    return deviceMapper.mapSingleJoint(&yarp::dev::ITorqueControlRaw::setRefTorqueRaw, j, t);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::setRefTorques(const double * t)
{
    return deviceMapper.mapAllJoints(&yarp::dev::ITorqueControlRaw::setRefTorquesRaw, t);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::setRefTorques(int n_joint, const int * joints, const double * t)
{
    return deviceMapper.mapJointGroup(&yarp::dev::ITorqueControlRaw::setRefTorquesRaw, n_joint, joints, t);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::getMotorTorqueParams(int j,  yarp::dev::MotorTorqueParameters * params)
{
    CHECK_JOINT(j);
    return deviceMapper.mapSingleJoint(&yarp::dev::ITorqueControlRaw::getMotorTorqueParamsRaw, j, params);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::setMotorTorqueParams(int j, const yarp::dev::MotorTorqueParameters params)
{
    CHECK_JOINT(j);
    return deviceMapper.mapSingleJoint(&yarp::dev::ITorqueControlRaw::setMotorTorqueParamsRaw, j, params);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::getTorque(int j, double * t)
{
    CHECK_JOINT(j);
    return deviceMapper.mapSingleJoint(&yarp::dev::ITorqueControlRaw::getTorqueRaw, j, t);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::getTorques(double * t)
{
    return deviceMapper.mapAllJoints(&yarp::dev::ITorqueControlRaw::getTorquesRaw, t);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::getTorqueRange(int j, double * min, double * max)
{
    CHECK_JOINT(j);
    return deviceMapper.mapSingleJoint(&yarp::dev::ITorqueControlRaw::getTorqueRangeRaw, j, min, max);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::getTorqueRanges(double * mins, double * maxs)
{
    return deviceMapper.mapAllJoints(&yarp::dev::ITorqueControlRaw::getTorqueRangesRaw, mins, maxs);
}

// -----------------------------------------------------------------------------
