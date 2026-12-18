// -*- mode:C++; tab-width:4; c-basic-offset:4; indent-tabs-mode:nil -*-

#include "CanBusBroker.hpp"

using namespace roboticslab;

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::velocityMove(int j, double spd)
{
    CHECK_JOINT(j);
    using raw_t = yarp::dev::IVelocityControlRaw;
    return deviceMapper.mapSingleJoint<raw_t, double>(&raw_t::velocityMoveRaw, j, spd);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::velocityMove(const double * spds)
{
    return deviceMapper.mapAllJoints(&yarp::dev::IVelocityControlRaw::velocityMoveRaw, spds);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::velocityMove(int n_joint, const int * joints, const double * spds)
{
    return deviceMapper.mapJointGroup(&yarp::dev::IVelocityControlRaw::velocityMoveRaw, n_joint, joints, spds);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::getTargetVelocity(int joint, double * vel)
{
    CHECK_JOINT(joint);
    return deviceMapper.mapSingleJoint(&yarp::dev::IVelocityControlRaw::getTargetVelocityRaw, joint, vel);
}

// ------------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::getTargetVelocities(double * vels)
{
    return deviceMapper.mapAllJoints(&yarp::dev::IVelocityControlRaw::getTargetVelocitiesRaw, vels);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::getTargetVelocities(int n_joint, const int * joints, double * vels)
{
    return deviceMapper.mapJointGroup(&yarp::dev::IVelocityControlRaw::getTargetVelocitiesRaw, n_joint, joints, vels);
}

// -----------------------------------------------------------------------------
