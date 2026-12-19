// -*- mode:C++; tab-width:4; c-basic-offset:4; indent-tabs-mode:nil -*-

#include "CanBusBroker.hpp"

#if YARP_VERSION_COMPARE(>=, 4, 1, 0)
#define CHECK_SENSOR(idx, out) do { std::size_t n; auto ret = getNrOfThreeAxisAngularAccelerometers(n); if (!ret || (idx) < 0 || (idx) > n - 1) return out; } while (0)
#else
#define CHECK_SENSOR(idx, ret) do { int n = getNrOfThreeAxisAngularAccelerometers(); if ((idx) < 0 || (idx) > n - 1) return ret; } while (0)
#endif

using namespace roboticslab;

// -----------------------------------------------------------------------------

#if YARP_VERSION_COMPARE(>=, 4, 1, 0)
yarp::dev::ReturnValue CanBusBroker::getNrOfThreeAxisAngularAccelerometers(std::size_t & num) const
{
    return deviceMapper.getConnectedSensors<yarp::dev::IThreeAxisAngularAccelerometers>(num);
}
#else
std::size_t CanBusBroker::getNrOfThreeAxisAngularAccelerometers() const
{
    return deviceMapper.getConnectedSensors<yarp::dev::IThreeAxisAngularAccelerometers>();
}
#endif

// -----------------------------------------------------------------------------

yarp::dev::MAS_status CanBusBroker::getThreeAxisAngularAccelerometerStatus(std::size_t sens_index) const
{
    CHECK_SENSOR(sens_index, yarp::dev::MAS_ERROR);
    return deviceMapper.getSensorStatus(&yarp::dev::IThreeAxisAngularAccelerometers::getThreeAxisAngularAccelerometerStatus, sens_index);
}

// -----------------------------------------------------------------------------

#if YARP_VERSION_COMPARE(>=, 4, 1, 0)
yarp::dev::ReturnValue CanBusBroker::getThreeAxisAngularAccelerometerName(std::size_t sens_index, std::string & name) const
#else
bool CanBusBroker::getThreeAxisAngularAccelerometerName(std::size_t sens_index, std::string & name) const
#endif
{
#if YARP_VERSION_COMPARE(>=, 4, 1, 0)
    CHECK_SENSOR(sens_index, yarp::dev::ReturnValue_error_input_out_of_bounds);
#else
    CHECK_SENSOR(sens_index, false);
#endif
    return deviceMapper.getSensorOutput(&yarp::dev::IThreeAxisAngularAccelerometers::getThreeAxisAngularAccelerometerName, sens_index, name);
}

// -----------------------------------------------------------------------------

#if YARP_VERSION_COMPARE(>=, 4, 1, 0)
yarp::dev::ReturnValue CanBusBroker::getThreeAxisAngularAccelerometerFrameName(std::size_t sens_index, std::string & frameName) const
#else
bool CanBusBroker::getThreeAxisAngularAccelerometerFrameName(std::size_t sens_index, std::string & frameName) const
#endif
{
#if YARP_VERSION_COMPARE(>=, 4, 1, 0)
    CHECK_SENSOR(sens_index, yarp::dev::ReturnValue_error_input_out_of_bounds);
#else
    CHECK_SENSOR(sens_index, false);
#endif
    return deviceMapper.getSensorOutput(&yarp::dev::IThreeAxisAngularAccelerometers::getThreeAxisAngularAccelerometerFrameName, sens_index, frameName);
}

// -----------------------------------------------------------------------------

#if YARP_VERSION_COMPARE(>=, 4, 1, 0)
yarp::dev::ReturnValue CanBusBroker::getThreeAxisAngularAccelerometerMeasure(std::size_t sens_index, yarp::sig::Vector & out, double & timestamp) const
#else
bool CanBusBroker::getThreeAxisAngularAccelerometerMeasure(std::size_t sens_index, yarp::sig::Vector & out, double & timestamp) const
#endif
{
#if YARP_VERSION_COMPARE(>=, 4, 1, 0)
    CHECK_SENSOR(sens_index, yarp::dev::ReturnValue_error_input_out_of_bounds);
#else
    CHECK_SENSOR(sens_index, false);
#endif
    return deviceMapper.getSensorOutput(&yarp::dev::IThreeAxisAngularAccelerometers::getThreeAxisAngularAccelerometerMeasure, sens_index, out, timestamp);
}

// -----------------------------------------------------------------------------
