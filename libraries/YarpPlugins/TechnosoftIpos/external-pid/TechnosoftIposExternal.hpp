// -*- mode:C++; tab-width:4; c-basic-offset:4; indent-tabs-mode:nil -*-

#ifndef __TECHNOSOFT_IPOS_EXTERNAL_HPP__
#define __TECHNOSOFT_IPOS_EXTERNAL_HPP__

#include <atomic>
#include <mutex>

#include "TechnosoftIposBase.hpp"
#include "TrapezoidalTrajectory.hpp"

namespace roboticslab
{

/**
 * @ingroup TechnosoftIpos
 * @brief A TechnosoftIposBase implementation using an external (TEO board) PID.
 */
class TechnosoftIposExternal : public TechnosoftIposBase
{
public:
    using TechnosoftIposBase::TechnosoftIposBase;

    //  --------- DeviceDriver declarations. Implementation in DeviceDriverImpl.cpp ---------

    bool open(yarp::os::Searchable & config) override;
    bool close() override;

    //  --------- ICanBusSharer declarations. Implementation in ICanBusSharerImpl.cpp ---------

    bool initialize() override;
    bool synchronize(double timestamp) override;

    //  --------- IControlModeRaw declarations. Implementation in IControlModeRawImpl.cpp ---------

    yarp::dev::ReturnValue getAvailableControlModesRaw(int j, std::vector<yarp::dev::SelectableControlModeEnum> & avail) override;
    yarp::dev::ReturnValue getControlModeRaw(int j, yarp::dev::ControlModeEnum & mode) override;
    yarp::dev::ReturnValue setControlModeRaw(int j, yarp::dev::SelectableControlModeEnum mode) override;

    //  ---------- IImpedanceControlRaw declarations. Implementation in IImpedanceControlRawImpl.cpp ----------

    yarp::dev::ReturnValue getImpedanceRaw(int j, double * stiffness, double * damping) override;
    yarp::dev::ReturnValue setImpedanceRaw(int j, double stiffness, double damping) override;
    yarp::dev::ReturnValue setImpedanceOffsetRaw(int j, double offset) override;
    yarp::dev::ReturnValue getImpedanceOffsetRaw(int j, double * offset) override;
    yarp::dev::ReturnValue getCurrentImpedanceLimitRaw(int j, double * min_stiff, double * max_stiff, double * min_damp, double * max_damp) override;

    //  ---------- IInteractionModeRaw declarations. Implementation in IInteractionModeRawImpl.cpp ----------

    yarp::dev::ReturnValue getInteractionModeRaw(int axis, yarp::dev::InteractionModeEnum & mode) override;
    yarp::dev::ReturnValue setInteractionModeRaw(int axis, yarp::dev::InteractionModeEnum mode) override;

    //  --------- IPidControlRaw declarations. Implementation in IPidControlRawImpl.cpp ---------

    yarp::dev::ReturnValue getAvailablePidsRaw(int j, std::vector<yarp::dev::PidControlTypeEnum> & avail) override;
    yarp::dev::ReturnValue setPidRaw(const yarp::dev::PidControlTypeEnum & pidtype, int j, const yarp::dev::Pid & pid) override;
    yarp::dev::ReturnValue setPidReferenceRaw(const yarp::dev::PidControlTypeEnum & pidtype, int j, double ref) override;
    yarp::dev::ReturnValue setPidErrorLimitRaw(const yarp::dev::PidControlTypeEnum & pidtype, int j, double limit) override;
    yarp::dev::ReturnValue getPidErrorRaw(const yarp::dev::PidControlTypeEnum & pidtype, int j, double * err) override;
    yarp::dev::ReturnValue getPidOutputRaw(const yarp::dev::PidControlTypeEnum & pidtype, int j, double * out) override;
    yarp::dev::ReturnValue getPidRaw(const yarp::dev::PidControlTypeEnum & pidtype, int j, yarp::dev::Pid * pid) override;
    yarp::dev::ReturnValue getPidOffsetRaw(const yarp::dev::PidControlTypeEnum & pidtype, int j, double & v) override;
    yarp::dev::ReturnValue getPidFeedforwardRaw(const yarp::dev::PidControlTypeEnum & pidtype, int j, double & v) override;
    yarp::dev::ReturnValue getPidExtraInfoRaw(const yarp::dev::PidControlTypeEnum & pidtype, int j, yarp::dev::PidExtraInfo & info) override;
    yarp::dev::ReturnValue getPidExtraInfosRaw(const yarp::dev::PidControlTypeEnum & pidtype, std::vector<yarp::dev::PidExtraInfo> & info) override;
    yarp::dev::ReturnValue getPidReferenceRaw(const yarp::dev::PidControlTypeEnum & pidtype, int j, double * ref) override;
    yarp::dev::ReturnValue getPidErrorLimitRaw(const yarp::dev::PidControlTypeEnum & pidtype, int j, double * limit) override;
    yarp::dev::ReturnValue resetPidRaw(const yarp::dev::PidControlTypeEnum & pidtype, int j) override;
    yarp::dev::ReturnValue disablePidRaw(const yarp::dev::PidControlTypeEnum & pidtype, int j) override;
    yarp::dev::ReturnValue enablePidRaw(const yarp::dev::PidControlTypeEnum & pidtype, int j) override;
    yarp::dev::ReturnValue setPidOffsetRaw(const yarp::dev::PidControlTypeEnum & pidtype, int j, double v) override;
    yarp::dev::ReturnValue setPidFeedforwardRaw(const yarp::dev::PidControlTypeEnum & pidtype, int j, double v) override;
    yarp::dev::ReturnValue isPidEnabledRaw(const yarp::dev::PidControlTypeEnum & pidtype, int j, bool & enabled) override;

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
    void onPositionLimitTriggered() override;
    void reset() override;

    yarp::conf::vocab32_t initialInteractionMode {0};
    std::atomic<yarp::dev::InteractionModeEnum> actualInteractionMode {yarp::dev::InteractionModeEnum::VOCAB_IM_UNKNOWN};

    std::mutex pidMutex;

    yarp::dev::Pid * activePid {nullptr};
    yarp::dev::Pid positionPid;
    yarp::dev::Pid impedancePid;

    double positionReference {0.0};
    double errorLimit {0.0};
    double proportionalError {0.0};
    double integralError {0.0};

    TrapezoidalTrajectory trajectory;

    std::atomic<bool> enableCsv {false};
};

} // namespace roboticslab

#endif // __TECHNOSOFT_IPOS_EXTERNAL_HPP__
