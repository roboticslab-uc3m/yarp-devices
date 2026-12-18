// -*- mode:C++; tab-width:4; c-basic-offset:4; indent-tabs-mode:nil -*-

#include "CanBusBroker.hpp"

using namespace roboticslab;

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::calibrateAxisWithParams(int axis, unsigned int type, double p1, double p2, double p3)
{
    CHECK_JOINT(axis);
    return deviceMapper.mapSingleJoint(&yarp::dev::IControlCalibrationRaw::calibrateAxisWithParamsRaw, axis, type, p1, p2, p3);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::setCalibrationParameters(int axis, const yarp::dev::CalibrationParameters & params)
{
    CHECK_JOINT(axis);
    return deviceMapper.mapSingleJoint(&yarp::dev::IControlCalibrationRaw::setCalibrationParametersRaw, axis, params);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue CanBusBroker::calibrationDone(int j)
{
    CHECK_JOINT(j);
    return deviceMapper.mapSingleJoint(&yarp::dev::IControlCalibrationRaw::calibrationDoneRaw, j);
}

// -----------------------------------------------------------------------------
