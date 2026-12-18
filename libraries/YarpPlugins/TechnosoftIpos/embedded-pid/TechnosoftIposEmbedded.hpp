// -*- mode:C++; tab-width:4; c-basic-offset:4; indent-tabs-mode:nil -*-

#ifndef __TECHNOSOFT_IPOS_EMBEDDED_HPP__
#define __TECHNOSOFT_IPOS_EMBEDDED_HPP__

#include <atomic>
#include <bitset>

#include "TechnosoftIposBase.hpp"
#include "embedded-pid/InterpolatedPositionBuffer.hpp"

namespace roboticslab
{

/**
 * @ingroup TechnosoftIpos
 * @brief A TechnosoftIposBase implementation using the firmware-embedded PID.
 */
class TechnosoftIposEmbedded : public TechnosoftIposBase
{
public:
    using TechnosoftIposBase::TechnosoftIposBase;

    //  --------- DeviceDriver declarations. Implementation in DeviceDriverImpl.cpp ---------

    bool open(yarp::os::Searchable & config) override;
    bool close() override;

    //  --------- ICanBusSharer declarations. Implementation in ICanBusSharerImpl.cpp ---------

    bool synchronize(double timestamp) override;

    //  --------- IControlModeRaw declarations. Implementation in IControlModeRawImpl.cpp ---------

    yarp::dev::ReturnValue getAvailableControlModesRaw(int j, std::vector<yarp::dev::SelectableControlModeEnum> & avail) override;
    yarp::dev::ReturnValue getControlModeRaw(int j, yarp::dev::ControlModeEnum & mode) override;
    yarp::dev::ReturnValue setControlModeRaw(int j, yarp::dev::SelectableControlModeEnum mode) override;

    // ------- IPositionControlRaw declarations. Implementation in IPositionControlRawImpl.cpp -------

    yarp::dev::ReturnValue positionMoveRaw(int j, double ref) override;
    yarp::dev::ReturnValue relativeMoveRaw(int j, double delta) override;
    yarp::dev::ReturnValue checkMotionDoneRaw(int j, bool & flag) override;
    yarp::dev::ReturnValue setTrajSpeedRaw(int j, double sp) override;
    yarp::dev::ReturnValue setTrajAccelerationRaw(int j, double acc) override;
    yarp::dev::ReturnValue getTrajSpeedRaw(int j, double * ref) override;
    yarp::dev::ReturnValue getTrajAccelerationRaw(int j, double * acc) override;
    yarp::dev::ReturnValue stopRaw(int j) override;
    yarp::dev::ReturnValue getTargetPositionRaw(int joint, double * ref) override;

    // ------- IPositionDirectRaw declarations. Implementation in IPositionDirectRawImpl.cpp -------

    yarp::dev::ReturnValue setPositionRaw(int j, double ref) override;
    yarp::dev::ReturnValue getRefPositionRaw(int joint, double * ref) override;

    // ------- IRemoteVariablesRaw declarations. Implementation in IRemoteVariablesRawImpl.cpp -------

    yarp::dev::ReturnValue getRemoteVariableRaw(std::string key, yarp::os::Bottle & val) override;
    yarp::dev::ReturnValue setRemoteVariableRaw(std::string key, const yarp::os::Bottle & val) override;
    yarp::dev::ReturnValue getRemoteVariablesListRaw(yarp::os::Bottle * listOfKeys) override;

    //  --------- IVelocityControlRaw declarations. Implementation in IVelocityControlRawImpl.cpp ---------

    yarp::dev::ReturnValue velocityMoveRaw(int j, double sp) override;
    yarp::dev::ReturnValue getTargetVelocityRaw(int joint, double * vel) override;

private:
    void interpretModesOfOperation(std::int8_t modesOfOperation) override;
    void interpretIpStatus(std::uint16_t ipStatus) override;
    void onPositionLimitTriggered() override;
    void reset() override;

    InterpolatedPositionBuffer * ipBuffer {nullptr};
    std::string ipMode;
    int ipPeriodMs {0};

    std::bitset<16> ipStatus;

    std::atomic<bool> ipMotionStarted {false};
    std::atomic<bool> ipBufferFilled {false};
    std::atomic<bool> ipBufferEnabled {false};

    std::atomic<bool> enableSync {false};
    std::atomic<bool> enableCsv {false};

    std::atomic<double> targetPosition {0.0};
    std::atomic<double> targetVelocity {0.0};
};

} // namespace roboticslab

#endif // __TECHNOSOFT_IPOS_EMBEDDED_HPP__
