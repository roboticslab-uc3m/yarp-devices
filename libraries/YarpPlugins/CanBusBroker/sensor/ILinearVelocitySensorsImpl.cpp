// -*- mode:C++; tab-width:4; c-basic-offset:4; indent-tabs-mode:nil -*-

#include "CanBusBroker.hpp"

#if YARP_VERSION_COMPARE(>=, 4, 1, 0)
#define CHECK_SENSOR(idx, out) do { std::size_t n; auto ret = getNrOfLinearVelocitySensors(n); if (!ret || (idx) < 0 || (idx) > n - 1) return out; } while (0)
#else
#define CHECK_SENSOR(idx, ret) do { int n = getNrOfLinearVelocitySensors(); if ((idx) < 0 || (idx) > n - 1) return ret; } while (0)
#endif

using namespace roboticslab;

// -----------------------------------------------------------------------------

#if YARP_VERSION_COMPARE(>=, 4, 1, 0)
yarp::dev::ReturnValue CanBusBroker::getNrOfLinearVelocitySensors(std::size_t & num) const
{
    return deviceMapper.getConnectedSensors<yarp::dev::ILinearVelocitySensors>(num);
}
#else
std::size_t CanBusBroker::getNrOfLinearVelocitySensors() const
{
    return deviceMapper.getConnectedSensors<yarp::dev::ILinearVelocitySensors>();
}
#endif

// -----------------------------------------------------------------------------

yarp::dev::MAS_status CanBusBroker::getLinearVelocitySensorStatus(std::size_t sens_index) const
{
    CHECK_SENSOR(sens_index, yarp::dev::MAS_ERROR);
    return deviceMapper.getSensorStatus(&yarp::dev::ILinearVelocitySensors::getLinearVelocitySensorStatus, sens_index);
}

// -----------------------------------------------------------------------------

#if YARP_VERSION_COMPARE(>=, 4, 1, 0)
yarp::dev::ReturnValue CanBusBroker::getLinearVelocitySensorName(std::size_t sens_index, std::string & name) const
#else
bool CanBusBroker::getLinearVelocitySensorName(std::size_t sens_index, std::string & name) const
#endif
{
#if YARP_VERSION_COMPARE(>=, 4, 1, 0)
    CHECK_SENSOR(sens_index, yarp::dev::ReturnValue_error_input_out_of_bounds);
#else
    CHECK_SENSOR(sens_index, false);
#endif
    return deviceMapper.getSensorOutput(&yarp::dev::ILinearVelocitySensors::getLinearVelocitySensorName, sens_index, name);
}

// -----------------------------------------------------------------------------

#if YARP_VERSION_COMPARE(>=, 4, 1, 0)
yarp::dev::ReturnValue CanBusBroker::getLinearVelocitySensorFrameName(std::size_t sens_index, std::string & frameName) const
#else
bool CanBusBroker::getLinearVelocitySensorFrameName(std::size_t sens_index, std::string & frameName) const
#endif
{
#if YARP_VERSION_COMPARE(>=, 4, 1, 0)
    CHECK_SENSOR(sens_index, yarp::dev::ReturnValue_error_input_out_of_bounds);
#else
    CHECK_SENSOR(sens_index, false);
#endif
    return deviceMapper.getSensorOutput(&yarp::dev::ILinearVelocitySensors::getLinearVelocitySensorFrameName, sens_index, frameName);
}

// -----------------------------------------------------------------------------

#if YARP_VERSION_COMPARE(>=, 4, 1, 0)
yarp::dev::ReturnValue CanBusBroker::getLinearVelocitySensorMeasure(std::size_t sens_index, yarp::sig::Vector & xyz, double & timestamp) const
#else
bool CanBusBroker::getLinearVelocitySensorMeasure(std::size_t sens_index, yarp::sig::Vector & xyz, double & timestamp) const
#endif
{
#if YARP_VERSION_COMPARE(>=, 4, 1, 0)
    CHECK_SENSOR(sens_index, yarp::dev::ReturnValue_error_input_out_of_bounds);
#else
    CHECK_SENSOR(sens_index, false);
#endif
    return deviceMapper.getSensorOutput(&yarp::dev::ILinearVelocitySensors::getLinearVelocitySensorMeasure, sens_index, xyz, timestamp);
}

// -----------------------------------------------------------------------------
