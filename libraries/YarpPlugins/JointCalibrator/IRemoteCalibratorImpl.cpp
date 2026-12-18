// -*- mode:C++; tab-width:4; c-basic-offset:4; indent-tabs-mode:nil -*-

#include "JointCalibrator.hpp"

#include <cmath> // std::abs

#include <numeric> // std::iota

#include <yarp/os/LogStream.h>
#include <yarp/os/SystemClock.h>

#include "LogComponent.hpp"

constexpr double MOTION_CHECK_INTERVAL = 0.1; // seconds
constexpr double POSITION_EPSILON = 0.01; // degrees

yarp::dev::ReturnValue JointCalibrator::move(const std::vector<int> & joints, const MovementSpecs & specs)
{
    for (int joint : joints)
    {
        if (joint < 0 || joint > m_joints - 1)
        {
            yCError(JC) << "Invalid joint id: %d" << joint;
            return yarp::dev::ReturnValue_error_input_out_of_bounds;
        }
    }

    std::vector<double> encs(m_joints);

    if (!iEncoders->getEncoders(encs.data()))
    {
        yCError(JC) << "Unable to retrieve initial position";
        return yarp::dev::ReturnValue_error_method_failed;
    }

    std::vector<int> ids;

    for (int joint : joints)
    {
        if (std::abs(encs[joint] - specs.pos[joint]) < POSITION_EPSILON)
        {
            yCInfo(JC) << "Joint" << joint << "already in target position";
            continue;
        }

        ids.push_back(joint);
    }

    if (ids.empty())
    {
        yCInfo(JC) << "All joints in target position, not moving";
        return yarp::dev::ReturnValue_ok;
    }

    std::vector<double> initialRefSpeeds(ids.size());

    if (!iPositionControl->getTrajSpeeds(ids.size(), ids.data(), initialRefSpeeds.data()))
    {
        yCError(JC) << "Unable to retrieve initial reference speeds";
        return yarp::dev::ReturnValue_error_method_failed;
    }

    std::vector<double> initialRefAccs(ids.size());

    if (!iPositionControl->getTrajAccelerations(ids.size(), ids.data(), initialRefAccs.data()))
    {
        yCError(JC) << "Unable to retrieve initial reference accelerations";
        return yarp::dev::ReturnValue_error_method_failed;
    }

    if (!iControlMode->setControlModes(ids, std::vector(ids.size(), yarp::dev::SelectableControlModeEnum::VOCAB_CM_POSITION)))
    {
        yCError(JC) << "Unable to switch to position mode";
        return yarp::dev::ReturnValue_error_method_failed;
    }

    std::vector<double> targetRefSpeeds;
    std::vector<double> targetRefAccs;
    std::vector<double> targets;

    for (int id : ids)
    {
        targetRefSpeeds.push_back(specs.vel[id]);
        targetRefAccs.push_back(specs.acc[id]);
        targets.push_back(specs.pos[id]);
    }

    if (!iPositionControl->setTrajSpeeds(ids.size(), ids.data(), targetRefSpeeds.data()))
    {
        yCError(JC) << "Unable to set new reference speeds";
        return yarp::dev::ReturnValue_error_method_failed;
    }

    if (!iPositionControl->setTrajAccelerations(ids.size(), ids.data(), targetRefAccs.data()))
    {
        yCError(JC) << "Unable to set new reference accelerations";
        return yarp::dev::ReturnValue_error_method_failed;
    }

    if (!iPositionControl->positionMove(ids.size(), ids.data(), targets.data()))
    {
        yCError(JC) << "Unable to move motors to new position";
        return yarp::dev::ReturnValue_error_method_failed;
    }

    if (!m_block)
    {
        return yarp::dev::ReturnValue_ok;
    }

    bool ok = true;
    bool done = false;

    do
    {
        yarp::os::SystemClock::delaySystem(MOTION_CHECK_INTERVAL);

        if (!iPositionControl->checkMotionDone(ids, done))
        {
            yCWarning(JC) << "Unable to check motion completion";
            ok = false;
            break;
        }
    }
    while (!done);

    if (!iEncoders->getEncoders(encs.data()))
    {
        yCWarning(JC) << "Unable to retrieve target position";
        ok = false;
    }

    for (int id : ids)
    {
        if (std::abs(encs[id] - specs.pos[id]) > POSITION_EPSILON)
        {
            yCWarning(JC) << "Joint" << id << "has not reached the desired position";
            ok = false;
        }
    }

    if (!iPositionControl->setTrajSpeeds(ids.size(), ids.data(), initialRefSpeeds.data()))
    {
        yCWarning(JC) << "Unable to restore initial reference speeds";
        ok = false;
    }

    if (!iPositionControl->setTrajAccelerations(ids.size(), ids.data(), initialRefAccs.data()))
    {
        yCWarning(JC) << "Unable to restore initial reference accelerations";
        ok = false;
    }

    return ok ? yarp::dev::ReturnValue_ok : yarp::dev::ReturnValue_error_method_failed;
}

yarp::dev::ReturnValue JointCalibrator::calibrateSingleJoint(int j)
{
    yCWarning(JC) << "calibrateSingleJoint() not supported";
    return yarp::dev::ReturnValue_error_not_implemented_by_device;
}

yarp::dev::ReturnValue JointCalibrator::calibrateWholePart()
{
    yCWarning(JC) << "calibrateWholePart() not supported";
    return yarp::dev::ReturnValue_error_not_implemented_by_device;
}

yarp::dev::ReturnValue JointCalibrator::homingSingleJoint(int j)
{
    yCInfo(JC) << "Performing homing procedure on joint" << j;
    std::vector<int> targets{j};
    return move(targets, homeSpecs);
}

yarp::dev::ReturnValue JointCalibrator::homingWholePart()
{
    yCInfo(JC) << "Performing homing procedure on whole part";
    std::vector<int> targets(m_joints);
    std::iota(targets.begin(), targets.end(), 0);
    return move(targets, homeSpecs);
}

yarp::dev::ReturnValue JointCalibrator::parkSingleJoint(int j, bool wait)
{
    yCInfo(JC) << "Performing park procedure on joint" << j;
    std::vector<int> targets{j};
    return move(targets, parkSpecs);
}

yarp::dev::ReturnValue JointCalibrator::parkWholePart()
{
    yCInfo(JC) << "Performing park procedure on whole part";
    std::vector<int> targets(m_joints);
    std::iota(targets.begin(), targets.end(), 0);
    return move(targets, parkSpecs);
}

yarp::dev::ReturnValue JointCalibrator::quitCalibrate()
{
    yCWarning(JC) << "quitCalibrate() not supported";
    return yarp::dev::ReturnValue_error_not_implemented_by_device;
}

yarp::dev::ReturnValue JointCalibrator::quitPark()
{
    yCWarning(JC) << "quitPark() not supported";
    return yarp::dev::ReturnValue_error_not_implemented_by_device;
}
