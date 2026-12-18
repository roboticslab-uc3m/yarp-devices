// -*- mode:C++; tab-width:4; c-basic-offset:4; indent-tabs-mode:nil -*-

#include "CanBusBroker.hpp"

#include <algorithm>
#include <memory>

using namespace roboticslab;

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::positionMove(int j, double ref)
{
    CHECK_JOINT(j);
    using raw_t = yarp::dev::IPositionControlRaw;
    return deviceMapper.mapSingleJoint<raw_t, double>(&raw_t::positionMoveRaw, j, ref);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::positionMove(const double * refs)
{
    return deviceMapper.mapAllJoints(&yarp::dev::IPositionControlRaw::positionMoveRaw, refs);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::positionMove(int n_joint, const int * joints, const double * refs)
{
    return deviceMapper.mapJointGroup(&yarp::dev::IPositionControlRaw::positionMoveRaw, n_joint, joints, refs);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::relativeMove(int j, double delta)
{
    CHECK_JOINT(j);
    using raw_t = yarp::dev::IPositionControlRaw;
    return deviceMapper.mapSingleJoint<raw_t, double>(&raw_t::relativeMoveRaw, j, delta);
}

// -----------------------------------------------------------------------------
yarp::dev::ReturnValue CanBusBroker::relativeMove(const double * deltas)
{
    return deviceMapper.mapAllJoints(&yarp::dev::IPositionControlRaw::relativeMoveRaw, deltas);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::relativeMove(int n_joint, const int * joints, const double * deltas)
{
    return deviceMapper.mapJointGroup(&yarp::dev::IPositionControlRaw::relativeMoveRaw, n_joint, joints, deltas);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::checkMotionDone(int j, bool & flag)
{
    CHECK_JOINT(j);
    return deviceMapper.mapSingleJoint(&yarp::dev::IPositionControlRaw::checkMotionDoneRaw, j, flag);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::checkMotionDone(bool & flag)
{
    using fn_t = yarp::dev::ReturnValue (yarp::dev::IPositionControlRaw::*)(bool &);
    fn_t check_fn = &yarp::dev::IPositionControlRaw::checkMotionDoneRaw;

    auto task = deviceMapper.createTask();
    const auto devices = deviceMapper.getMotorDevicesWithOffsets();
    auto sub_flags = std::make_unique<bool[]>(devices.size());
    bool ok = false;
    int n = 0;

    for (const auto & [device, offset] : devices)
    {
        if (auto * p = device ? device->getHandle<yarp::dev::IPositionControlRaw>() : nullptr; p)
        {
            ok |= (task->add(p, check_fn, std::ref(sub_flags[n++])), true);
        }
    }

    if (!ok || !task->dispatch())
    {
        return yarp::dev::ReturnValue_error_method_failed;
    }

    flag = std::all_of(sub_flags.get(), sub_flags.get() + devices.size(), [](bool b) { return b; });
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::checkMotionDone(const std::vector<int> & joints, bool & flag)
{
    using fn_t = yarp::dev::ReturnValue (yarp::dev::IPositionControlRaw::*)(const std::vector<int> &, bool &);
    fn_t check_fn = &yarp::dev::IPositionControlRaw::checkMotionDoneRaw;

    auto task = deviceMapper.createTask();
    auto devices = deviceMapper.getMotorDevicesWithIndices(joints.size(), joints.data()); // extend lifetime of vector of local indices
    auto sub_flags = std::make_unique<bool[]>(devices.size());
    bool ok = true;
    int n = 0;

    for (const auto & [device, localIndices, globalIndex] : devices)
    {
        if (auto * p = device ? device->getHandle<yarp::dev::IPositionControlRaw>() : nullptr; p)
        {
            ok |= (task->add(p, check_fn, localIndices, std::ref(sub_flags[n++])), true);
        }
    }

    if (!ok || !task->dispatch())
    {
        return yarp::dev::ReturnValue_error_method_failed;
    }

    flag = std::all_of(sub_flags.get(), sub_flags.get() + devices.size(), [](bool b) { return b; });
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::setTrajSpeed(int j, double spd)
{
    CHECK_JOINT(j);
    return deviceMapper.mapSingleJoint(&yarp::dev::IPositionControlRaw::setTrajSpeedRaw, j, spd);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::setTrajSpeeds(const double * spds)
{
    return deviceMapper.mapAllJoints(&yarp::dev::IPositionControlRaw::setTrajSpeedsRaw, spds);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::setTrajSpeeds(int n_joint, const int * joints, const double * spds)
{
    return deviceMapper.mapJointGroup(&yarp::dev::IPositionControlRaw::setTrajSpeedsRaw, n_joint, joints, spds);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::setTrajAcceleration(int j, double acc)
{
    CHECK_JOINT(j);
    return deviceMapper.mapSingleJoint(&yarp::dev::IPositionControlRaw::setTrajAccelerationRaw, j, acc);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::setTrajAccelerations(const double * accs)
{
    return deviceMapper.mapAllJoints(&yarp::dev::IPositionControlRaw::setTrajAccelerationsRaw, accs);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::setTrajAccelerations(int n_joint, const int * joints, const double * accs)
{
    return deviceMapper.mapJointGroup(&yarp::dev::IPositionControlRaw::setTrajAccelerationsRaw, n_joint, joints, accs);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::getTrajSpeed(int j, double * spd)
{
    CHECK_JOINT(j);
    return deviceMapper.mapSingleJoint(&yarp::dev::IPositionControlRaw::getTrajSpeedRaw, j, spd);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::getTrajSpeeds(double * spds)
{
    return deviceMapper.mapAllJoints(&yarp::dev::IPositionControlRaw::getTrajSpeedsRaw, spds);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::getTrajSpeeds(int n_joint, const int * joints, double * spds)
{
    return deviceMapper.mapJointGroup(&yarp::dev::IPositionControlRaw::getTrajSpeedsRaw, n_joint, joints, spds);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::getTrajAcceleration(int j, double * acc)
{
    CHECK_JOINT(j);
    return deviceMapper.mapSingleJoint(&yarp::dev::IPositionControlRaw::getTrajAccelerationRaw, j, acc);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::getTrajAccelerations(double * accs)
{
    return deviceMapper.mapAllJoints(&yarp::dev::IPositionControlRaw::getTrajAccelerationsRaw, accs);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::getTrajAccelerations(int n_joint, const int * joints, double * accs)
{
    return deviceMapper.mapJointGroup(&yarp::dev::IPositionControlRaw::getTrajAccelerationsRaw, n_joint, joints, accs);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::stop(int j)
{
    CHECK_JOINT(j);
    using raw_t = yarp::dev::IPositionControlRaw;
    return deviceMapper.mapSingleJoint<raw_t>(&raw_t::stopRaw, j);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::stop()
{
    return deviceMapper.mapAllJoints(&yarp::dev::IPositionControlRaw::stopRaw);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::stop(int n_joint, const int * joints)
{
    return deviceMapper.mapJointGroup(&yarp::dev::IPositionControlRaw::stopRaw, n_joint, joints);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::getTargetPosition(int joint, double * ref)
{
    CHECK_JOINT(joint);
    return deviceMapper.mapSingleJoint(&yarp::dev::IPositionControlRaw::getTargetPositionRaw, joint, ref);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::getTargetPositions(double * refs)
{
    return deviceMapper.mapAllJoints(&yarp::dev::IPositionControlRaw::getTargetPositionsRaw, refs);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::getTargetPositions(int n_joint, const int * joints, double * refs)
{
    return deviceMapper.mapJointGroup(&yarp::dev::IPositionControlRaw::getTargetPositionsRaw, n_joint, joints, refs);
}

// -----------------------------------------------------------------------------
