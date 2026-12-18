// -*- mode:C++; tab-width:4; c-basic-offset:4; indent-tabs-mode:nil -*-

#ifndef __TECHNOSOFT_IPOS_BASE_HPP__
#define __TECHNOSOFT_IPOS_BASE_HPP__

#include <cstdint>

#include <atomic>
#include <bitset>
#include <memory>
#include <string>

#include <yarp/conf/numeric.h>

#include <yarp/os/Timer.h>

#include <yarp/dev/DeviceDriver.h>
#include <yarp/dev/IAxisInfo.h>
#include <yarp/dev/IControlLimits.h>
#include <yarp/dev/IControlMode.h>
#include <yarp/dev/ICurrentControl.h>
#include <yarp/dev/IEncodersTimed.h>
#include <yarp/dev/IImpedanceControl.h>
#include <yarp/dev/IInteractionMode.h>
#include <yarp/dev/IJointFault.h>
#include <yarp/dev/IMotor.h>
#include <yarp/dev/IMotorEncoders.h>
#include <yarp/dev/IPidControl.h>
#include <yarp/dev/IPositionControl.h>
#include <yarp/dev/IPositionDirect.h>
#include <yarp/dev/IRemoteVariables.h>
#include <yarp/dev/ITorqueControl.h>
#include <yarp/dev/IVelocityControl.h>
#include <yarp/dev/PolyDriver.h>

#include "CanOpenNode.hpp"
#include "CommandBuffer.hpp"
#include "EncoderRead.hpp"
#include "ICanBusSharer.hpp"
#include "PdoProtocol.hpp"
#include "StateObserver.hpp"

#include "TechnosoftIpos_ParamsParser.h"

#define CHECK_JOINT(j) do { if (std::size_t ax; getAxes(ax), (j) < 0 || (j) >= ax) return yarp::dev::ReturnValue_error_input_out_of_bounds; } while (0)
#define CHECK_MODE(mode) do { if ((mode) != actualControlMode) return yarp::dev::ReturnValue_error_not_ready; } while (0)

namespace roboticslab
{

/**
 * @ingroup TechnosoftIpos
 * @brief Base class for all proxied TechnosoftIpos implementations.
 */
class TechnosoftIposBase : public yarp::dev::DeviceDriver,
                           public yarp::dev::IAxisInfoRaw,
                           public yarp::dev::IControlLimitsRaw,
                           public yarp::dev::IControlModeRaw,
                           public yarp::dev::ICurrentControlRaw,
                           public yarp::dev::IEncodersTimedRaw,
                           public yarp::dev::IImpedanceControlRaw,
                           public yarp::dev::IInteractionModeRaw,
                           public yarp::dev::IJointFaultRaw,
                           public yarp::dev::IMotorRaw,
                           public yarp::dev::IMotorEncodersRaw,
                           public yarp::dev::IPidControlRaw,
                           public yarp::dev::IPositionControlRaw,
                           public yarp::dev::IPositionDirectRaw,
                           public yarp::dev::IRemoteVariablesRaw,
                           public yarp::dev::ITorqueControlRaw,
                           public yarp::dev::IVelocityControlRaw,
                           public ICanBusSharer
{
public:

    TechnosoftIposBase(const TechnosoftIpos_ParamsParser & _params)
        : params(_params)
    {}

    //  --------- DeviceDriver declarations. Implementation in DeviceDriverImpl.cpp ---------

    bool open(yarp::os::Searchable & config) override;
    bool close() override;

    //  --------- ICanBusSharer declarations. Implementation in ICanBusSharerImpl.cpp ---------

    unsigned int getId() override;
    std::vector<unsigned int> getAdditionalIds() override;
    bool notifyMessage(const can_message & message) override;
    bool initialize() override;
    bool finalize() override;
    bool registerSender(ICanSenderDelegate * sender) override;

    //  --------- IAxisInfoRaw declarations. Implementation in IAxisInfoRawImpl.cpp ---------

    yarp::dev::ReturnValue getAxisNameRaw(int axis, std::string & name) override;
    yarp::dev::ReturnValue getJointTypeRaw(int axis, yarp::dev::JointTypeEnum & type) override;

    //  --------- IControlLimitsRaw declarations. Implementation in IControlLimitsRawImpl.cpp ---------

    yarp::dev::ReturnValue setPosLimitsRaw(int axis, double min, double max) override;
    yarp::dev::ReturnValue getPosLimitsRaw(int axis, double * min, double * max) override;
    yarp::dev::ReturnValue setVelLimitsRaw(int axis, double min, double max) override;
    yarp::dev::ReturnValue getVelLimitsRaw(int axis, double * min, double * max) override;

    //  --------- IControlModeRaw declarations. Implementation in IControlModeRawImpl.cpp ---------

    yarp::dev::ReturnValue getControlModesRaw(std::vector<yarp::dev::ControlModeEnum> & modes) override
    { return getControlModeRaw(0, modes[0]); }

    yarp::dev::ReturnValue getControlModesRaw(const std::vector<int> & joints, std::vector<yarp::dev::ControlModeEnum> & modes) override
    { return getControlModeRaw(joints[0], modes[0]); }

    yarp::dev::ReturnValue setControlModesRaw(const std::vector<yarp::dev::SelectableControlModeEnum> & modes) override
    { return setControlModeRaw(0, modes[0]); }

    yarp::dev::ReturnValue setControlModesRaw(const std::vector<int> & joints, const std::vector<yarp::dev::SelectableControlModeEnum> & modes) override
    { return setControlModeRaw(joints[0], modes[0]); }

    //  --------- ICurrentControlRaw declarations. Implementation in ICurrentControlRawImpl.cpp ---------

    yarp::dev::ReturnValue getCurrentRaw(int m, double * curr) override;

    yarp::dev::ReturnValue getCurrentsRaw(double * currs) override
    { return getCurrentRaw(0, &currs[0]); }

    yarp::dev::ReturnValue getCurrentRangeRaw(int m, double * min, double * max) override;

    yarp::dev::ReturnValue getCurrentRangesRaw(double * min, double * max) override
    { return getCurrentRangeRaw(0, min, max); }

    yarp::dev::ReturnValue setRefCurrentRaw(int m, double curr) override;

    yarp::dev::ReturnValue setRefCurrentsRaw(const double * currs) override
    { return setRefCurrentRaw(0, currs[0]); }

    yarp::dev::ReturnValue setRefCurrentsRaw(int n_motor, const int * motors, const double * currs) override
    { return setRefCurrentRaw(motors[0], currs[0]); }

    yarp::dev::ReturnValue getRefCurrentRaw(int m, double * curr) override;

    yarp::dev::ReturnValue getRefCurrentsRaw(double * currs) override
    { return getRefCurrentRaw(0, &currs[0]); }

    //  ---------- IEncodersRaw declarations. Implementation in IEncodersRawImpl.cpp ----------

    yarp::dev::ReturnValue getAxes(std::size_t & ax) override;
    yarp::dev::ReturnValue resetEncoderRaw(int j) override;

    yarp::dev::ReturnValue resetEncodersRaw() override
    { return resetEncoderRaw(0); }

    yarp::dev::ReturnValue setEncoderRaw(int j, double val) override;

    yarp::dev::ReturnValue setEncodersRaw(const double * vals) override
    { return setEncoderRaw(0, vals[0]); }

    yarp::dev::ReturnValue getEncoderRaw(int j, double * v) override;

    yarp::dev::ReturnValue getEncodersRaw(double * encs) override
    { return getEncoderRaw(0, &encs[0]); }

    yarp::dev::ReturnValue getEncoderSpeedRaw(int j, double * sp) override;

    yarp::dev::ReturnValue getEncoderSpeedsRaw(double * spds) override
    { return getEncoderSpeedRaw(0, &spds[0]); }

    yarp::dev::ReturnValue getEncoderAccelerationRaw(int j, double * spds) override;

    yarp::dev::ReturnValue getEncoderAccelerationsRaw(double * accs) override
    { return getEncoderAccelerationRaw(0, &accs[0]); }

    yarp::dev::ReturnValue getEncoderTimedRaw(int j, double * encs, double * time) override;

    yarp::dev::ReturnValue getEncodersTimedRaw(double * encs, double * times) override
    { return getEncoderTimedRaw(0, &encs[0], &times[0]); }

    //  ---------- IImpedanceControlRaw declarations. Implementation in IImpedanceControlRawImpl.cpp ----------

    yarp::dev::ReturnValue getImpedanceRaw(int j, double * stiffness, double * damping) override
    { return ret_not_ok; }

    yarp::dev::ReturnValue setImpedanceRaw(int j, double stiffness, double damping) override
    { return ret_not_ok; }

    yarp::dev::ReturnValue setImpedanceOffsetRaw(int j, double offset) override
    { return ret_not_ok; }

    yarp::dev::ReturnValue getImpedanceOffsetRaw(int j, double * offset) override
    { return ret_not_ok; }

    yarp::dev::ReturnValue getCurrentImpedanceLimitRaw(int j, double * min_stiff, double * max_stiff, double * min_damp, double * max_damp) override
    { return ret_not_ok; }

    //  ---------- IInteractionModeRaw declarations. Implementation in IInteractionModeRawImpl.cpp ----------

    yarp::dev::ReturnValue getInteractionModeRaw(int axis, yarp::dev::InteractionModeEnum & mode) override
    { return ret_not_ok; }

    yarp::dev::ReturnValue getInteractionModesRaw(std::vector<yarp::dev::InteractionModeEnum> & modes) override
    { return getInteractionModeRaw(0, modes[0]); }

    yarp::dev::ReturnValue getInteractionModesRaw(const std::vector<int> & joints, std::vector<yarp::dev::InteractionModeEnum> & modes) override
    { return getInteractionModeRaw(joints[0], modes[0]); }

    yarp::dev::ReturnValue setInteractionModeRaw(int axis, yarp::dev::InteractionModeEnum mode) override
    { return ret_not_ok; }

    yarp::dev::ReturnValue setInteractionModesRaw(const std::vector<yarp::dev::InteractionModeEnum> & modes) override
    { return setInteractionModeRaw(0, modes[0]); }

    yarp::dev::ReturnValue setInteractionModesRaw(const std::vector<int> & joints, const std::vector<yarp::dev::InteractionModeEnum> & modes) override
    { return setInteractionModeRaw(joints[0], modes[0]); }

    //  ---------- IJointFaultRaw declarations. Implementation in IJointFaultRawImpl.cpp ----------

    yarp::dev::ReturnValue getLastJointFaultRaw(int j, int & fault, std::string & message) override;

    //  --------- IMotorRaw declarations. Implementation in IMotorRawImpl.cpp ---------

    yarp::dev::ReturnValue getNumberOfMotorsRaw(int * num) override;
    yarp::dev::ReturnValue getTemperatureRaw(int m, double * val) override;
    yarp::dev::ReturnValue getTemperaturesRaw(double * vals) override;
    yarp::dev::ReturnValue getTemperatureLimitRaw(int m, double * temp) override;
    yarp::dev::ReturnValue setTemperatureLimitRaw(int m, double temp) override;
    yarp::dev::ReturnValue getGearboxRatioRaw(int m, double * val) override;
    yarp::dev::ReturnValue setGearboxRatioRaw(int m, double val) override;

    //  --------- IMotorEncodersRaw declarations. Implementation in IMotorEncodersRawImpl.cpp ---------

    yarp::dev::ReturnValue getNumberOfMotorEncodersRaw(int * num) override;
    yarp::dev::ReturnValue resetMotorEncoderRaw(int m) override;

    yarp::dev::ReturnValue resetMotorEncodersRaw() override
    { return resetMotorEncoderRaw(0); }

    yarp::dev::ReturnValue setMotorEncoderCountsPerRevolutionRaw(int m, double cpr) override;
    yarp::dev::ReturnValue getMotorEncoderCountsPerRevolutionRaw(int m, double * cpr) override;
    yarp::dev::ReturnValue setMotorEncoderRaw(int m, double val) override;

    yarp::dev::ReturnValue setMotorEncodersRaw(const double * vals) override
    { return setMotorEncoderRaw(0, vals[0]); }

    yarp::dev::ReturnValue getMotorEncoderRaw(int m, double * v) override;

    yarp::dev::ReturnValue getMotorEncodersRaw(double * encs) override
    { return getMotorEncoderSpeedRaw(0, &encs[0]); }

    yarp::dev::ReturnValue getMotorEncoderTimedRaw(int m, double * encs, double * stamp) override;

    yarp::dev::ReturnValue getMotorEncodersTimedRaw(double * encs, double * stamps) override
    { return getMotorEncoderTimedRaw(0, &encs[0], &stamps[0]); }

    yarp::dev::ReturnValue getMotorEncoderSpeedRaw(int m, double * sp) override;

    yarp::dev::ReturnValue getMotorEncoderSpeedsRaw(double * spds) override
    { return getMotorEncoderSpeedRaw(0, &spds[0]); }

    yarp::dev::ReturnValue getMotorEncoderAccelerationRaw(int m, double * spds) override;

    yarp::dev::ReturnValue getMotorEncoderAccelerationsRaw(double * accs) override
    { return getMotorEncoderAccelerationRaw(0, &accs[0]); }

    //  --------- IPidControlRaw declarations. Implementation in IPidControlRawImpl.cpp ---------

    yarp::dev::ReturnValue getAvailablePidsRaw(int j, std::vector<yarp::dev::PidControlTypeEnum> & avail) override
    { return ret_not_ok; }

    yarp::dev::ReturnValue setPidRaw(const yarp::dev::PidControlTypeEnum & pidtype, int j, const yarp::dev::Pid & pid) override
    { return ret_not_ok; }

    yarp::dev::ReturnValue setPidsRaw(const yarp::dev::PidControlTypeEnum & pidtype, const yarp::dev::Pid * pids) override
    { return setPidRaw(pidtype, 0, pids[0]); }

    yarp::dev::ReturnValue setPidReferenceRaw(const yarp::dev::PidControlTypeEnum & pidtype, int j, double ref) override
    { return ret_not_ok; }

    yarp::dev::ReturnValue setPidReferencesRaw(const yarp::dev::PidControlTypeEnum & pidtype, const double * refs) override
    { return setPidReferenceRaw(pidtype, 0, refs[0]); }

    yarp::dev::ReturnValue setPidErrorLimitRaw(const yarp::dev::PidControlTypeEnum & pidtype, int j, double limit) override
    { return ret_not_ok; }

    yarp::dev::ReturnValue setPidErrorLimitsRaw(const yarp::dev::PidControlTypeEnum & pidtype, const double * limits) override
    { return setPidErrorLimitRaw(pidtype, 0, limits[0]); }

    yarp::dev::ReturnValue getPidErrorRaw(const yarp::dev::PidControlTypeEnum & pidtype, int j, double * err) override
    { return ret_not_ok; }

    yarp::dev::ReturnValue getPidErrorsRaw(const yarp::dev::PidControlTypeEnum & pidtype, double * errs) override
    { return getPidErrorRaw(pidtype, 0, &errs[0]); }

    yarp::dev::ReturnValue getPidOutputRaw(const yarp::dev::PidControlTypeEnum & pidtype, int j, double * out) override
    { return ret_not_ok; }

    yarp::dev::ReturnValue getPidOutputsRaw(const yarp::dev::PidControlTypeEnum & pidtype, double * outs) override
    { return getPidOutputRaw(pidtype, 0, &outs[0]); }

    yarp::dev::ReturnValue getPidRaw(const yarp::dev::PidControlTypeEnum & pidtype, int j, yarp::dev::Pid * pid) override
    { return ret_not_ok; }

    yarp::dev::ReturnValue getPidsRaw(const yarp::dev::PidControlTypeEnum & pidtype, yarp::dev::Pid * pids) override
    { return getPidRaw(pidtype, 0, &pids[0]); }

    yarp::dev::ReturnValue getPidOffsetRaw(const yarp::dev::PidControlTypeEnum & pidtype, int j, double & v) override
    { return ret_not_ok; }

    yarp::dev::ReturnValue getPidFeedforwardRaw(const yarp::dev::PidControlTypeEnum & pidtype, int j, double & v) override
    { return ret_not_ok; }

    yarp::dev::ReturnValue getPidExtraInfoRaw(const yarp::dev::PidControlTypeEnum & pidtype, int j, yarp::dev::PidExtraInfo & info) override
    { return ret_not_ok; }

    yarp::dev::ReturnValue getPidExtraInfosRaw(const yarp::dev::PidControlTypeEnum & pidtype, std::vector<yarp::dev::PidExtraInfo> & info) override
    { return ret_not_ok; }

    yarp::dev::ReturnValue getPidReferenceRaw(const yarp::dev::PidControlTypeEnum & pidtype, int j, double * ref) override
    { return ret_not_ok; }

    yarp::dev::ReturnValue getPidReferencesRaw(const yarp::dev::PidControlTypeEnum & pidtype, double * refs) override
    { return getPidReferenceRaw(pidtype, 0, &refs[0]); }

    yarp::dev::ReturnValue getPidErrorLimitRaw(const yarp::dev::PidControlTypeEnum & pidtype, int j, double * limit) override
    { return ret_not_ok; }

    yarp::dev::ReturnValue getPidErrorLimitsRaw(const yarp::dev::PidControlTypeEnum & pidtype, double * limits) override
    { return getPidErrorLimitRaw(pidtype, 0, &limits[0]); }

    yarp::dev::ReturnValue resetPidRaw(const yarp::dev::PidControlTypeEnum & pidtype, int j) override
    { return ret_not_ok; }

    yarp::dev::ReturnValue disablePidRaw(const yarp::dev::PidControlTypeEnum & pidtype, int j) override
    { return ret_not_ok; }

    yarp::dev::ReturnValue enablePidRaw(const yarp::dev::PidControlTypeEnum & pidtype, int j) override
    { return ret_not_ok; }

    yarp::dev::ReturnValue setPidOffsetRaw(const yarp::dev::PidControlTypeEnum & pidtype, int j, double v) override
    { return ret_not_ok; }

    yarp::dev::ReturnValue setPidFeedforwardRaw(const yarp::dev::PidControlTypeEnum & pidtype, int j, double v) override
    { return ret_not_ok; }

    yarp::dev::ReturnValue isPidEnabledRaw(const yarp::dev::PidControlTypeEnum & pidtype, int j, bool & enabled) override
    { return ret_not_ok; }

    // ------- IPositionControlRaw declarations. Implementation in IPositionControlRawImpl.cpp -------

    using yarp::dev::IPositionControlRaw::positionMoveRaw;

    yarp::dev::ReturnValue positionMoveRaw(const double * refs) override
    { return positionMoveRaw(0, refs[0]); }

    yarp::dev::ReturnValue positionMoveRaw(int n_joint, const int * joints, const double * refs) override
    { return positionMoveRaw(joints[0], refs[0]); }

    using yarp::dev::IPositionControlRaw::relativeMoveRaw;

    yarp::dev::ReturnValue relativeMoveRaw(const double * deltas) override
    { return relativeMoveRaw(0, deltas[0]); }

    yarp::dev::ReturnValue relativeMoveRaw(int n_joint, const int * joints, const double * deltas) override
    { return relativeMoveRaw(joints[0], deltas[0]); }

    using yarp::dev::IPositionControlRaw::checkMotionDoneRaw;

    yarp::dev::ReturnValue checkMotionDoneRaw(bool & flag) override
    { return checkMotionDoneRaw(0, flag); }

    yarp::dev::ReturnValue checkMotionDoneRaw(const std::vector<int> & joints, bool & flag) override
    { return checkMotionDoneRaw(joints[0], flag); }

    yarp::dev::ReturnValue setTrajSpeedsRaw(const double * spds) override
    { return setTrajSpeedRaw(0, spds[0]); }

    yarp::dev::ReturnValue setTrajSpeedsRaw(int n_joint, const int * joints, const double * spds) override
    { return setTrajSpeedRaw(joints[0], spds[0]); }

    using yarp::dev::IPositionControlRaw::setTrajAccelerationRaw;

    yarp::dev::ReturnValue setTrajAccelerationsRaw(const double * accs) override
    { return setTrajAccelerationRaw(0, accs[0]); }

    yarp::dev::ReturnValue setTrajAccelerationsRaw(int n_joint, const int * joints, const double * accs) override
    { return setTrajAccelerationRaw(joints[0], accs[0]); }

    yarp::dev::ReturnValue getTrajSpeedsRaw(double * spds) override
    { return getTrajSpeedRaw(0, &spds[0]); }

    yarp::dev::ReturnValue getTrajSpeedsRaw(int n_joint, const int * joints, double * spds) override
    { return getTrajSpeedRaw(joints[0], &spds[0]); }

    using yarp::dev::IPositionControlRaw::getTrajAccelerationRaw;

    yarp::dev::ReturnValue getTrajAccelerationsRaw(double * accs) override
    { return getTrajAccelerationRaw(0, &accs[0]); }

    yarp::dev::ReturnValue getTrajAccelerationsRaw(int n_joint, const int * joints, double * accs) override
    { return getTrajAccelerationRaw(joints[0], &accs[0]); }

    using yarp::dev::IPositionControlRaw::stopRaw;

    yarp::dev::ReturnValue stopRaw() override
    { return stopRaw(0); }

    yarp::dev::ReturnValue stopRaw(int n_joint, const int * joints) override
    { return stopRaw(joints[0]); }

    yarp::dev::ReturnValue getTargetPositionsRaw(double * refs) override
    { return getTargetPositionRaw(0, &refs[0]); }

    yarp::dev::ReturnValue getTargetPositionsRaw(int n_joint, const int * joints, double * refs) override
    { return getTargetPositionRaw(joints[0], &refs[0]); }

    // ------- IPositionDirectRaw declarations. Implementation in IPositionDirectRawImpl.cpp -------

    yarp::dev::ReturnValue setPositionsRaw(const double * refs) override
    { return setPositionRaw(0, refs[0]); }

    yarp::dev::ReturnValue setPositionsRaw(int n_joint, const int * joints, const double * refs) override
    { return setPositionRaw(joints[0], refs[0]); }

    yarp::dev::ReturnValue getRefPositionsRaw(double * refs) override
    { return getRefPositionRaw(0, &refs[0]); }

    yarp::dev::ReturnValue getRefPositionsRaw(int n_joint, const int * joints, double * refs) override
    { return getRefPositionRaw(joints[0], &refs[0]); }

    // -------- ITorqueControlRaw declarations. Implementation in ITorqueControlRawImpl.cpp --------

    yarp::dev::ReturnValue getRefTorqueRaw(int j, double * t) override;

    yarp::dev::ReturnValue getRefTorquesRaw(double * t) override
    { return getRefTorqueRaw(0, &t[0]); }

    yarp::dev::ReturnValue setRefTorqueRaw(int j, double t) override;

    yarp::dev::ReturnValue setRefTorquesRaw(int n_joint, const int * joints, const double * t) override
    { return setRefTorqueRaw(joints[0], t[0]); }

    yarp::dev::ReturnValue setRefTorquesRaw(const double * t) override
    { return setRefTorqueRaw(0, t[0]); }

    yarp::dev::ReturnValue getTorqueRaw(int j, double * t) override;

    yarp::dev::ReturnValue getTorquesRaw(double * t) override
    { return getTorqueRaw(0, &t[0]); }

    yarp::dev::ReturnValue getTorqueRangeRaw(int j, double * min, double * max) override;

    yarp::dev::ReturnValue getTorqueRangesRaw(double * min, double * max) override
    { return getTorqueRangeRaw(0, &min[0], &max[0]); }

    yarp::dev::ReturnValue getMotorTorqueParamsRaw(int j, yarp::dev::MotorTorqueParameters * params) override;
    yarp::dev::ReturnValue setMotorTorqueParamsRaw(int j, const yarp::dev::MotorTorqueParameters params) override;

    //  --------- IVelocityControlRaw declarations. Implementation in IVelocityControlRawImpl.cpp ---------

    using yarp::dev::IVelocityControlRaw::velocityMoveRaw;

    yarp::dev::ReturnValue velocityMoveRaw(const double * sp) override
    { return velocityMoveRaw(0, sp[0]); }

    yarp::dev::ReturnValue velocityMoveRaw(int n_joint, const int * joints, const double * spds) override
    { return velocityMoveRaw(joints[0], spds[0]); }

    yarp::dev::ReturnValue getTargetVelocitiesRaw(double * vels) override
    { return getTargetVelocityRaw(0, &vels[0]); }

    yarp::dev::ReturnValue getTargetVelocitiesRaw(int n_joint, const int * joints, double * vels) override
    { return getTargetVelocityRaw(joints[0], &vels[0]); }

protected:

    enum report_level { NONE, INFO, WARN, FAULT };
    enum limit_switch { POSITIVE, NEGATIVE, INACTIVE };

    struct report_storage
    {
        const char * reg;
        const std::bitset<16> & actual;
        const std::bitset<16> & stored;
    };

    bool reportBitToggle(report_storage report, int level, std::size_t pos, const char * msgSet, const char * msgReset = nullptr);

    virtual void interpretModesOfOperation(std::int8_t modesOfOperation) = 0;
    virtual void interpretIpStatus(std::uint16_t ipStatus) {}
    virtual void onPositionLimitTriggered() = 0;
    virtual void reset() = 0;

    //! Wait with timeout for requested control mode change.
    bool awaitControlMode(yarp::conf::vocab32_t mode);

    //! Convert position, speed or acceleration to internal units.
    double degreesToInternalUnits(double value, int derivativeOrder = 0) const;

    //! Convert position, speed or acceleration to degrees.
    double internalUnitsToDegrees(double value, int derivativeOrder = 0) const;

    //! Convert current to internal units.
    std::int16_t currentToInternalUnits(double value) const;

    //! Convert current to amperes.
    double internalUnitsToCurrent(std::int16_t value) const;

    //! Apply internal iPOS conversion to express drive peak current in amperes.
    double internalUnitsToPeakCurrent(std::int16_t value) const;

    //! Convert current (amperes) to torque (Nm).
    double currentToTorque(double current) const;

    //! Convert torque (Nm) to current (amperes).
    double torqueToCurrent(double torque) const;

    CanOpenNode * can {nullptr};
    CommandBuffer commandBuffer;

    std::unique_ptr<StateObserver> controlModeObserverPtr {new StateObserver(1.0)}; // arbitrary 1 second wait
    std::unique_ptr<EncoderRead> lastEncoderRead {nullptr};

    // read/write, no concurrent access

    std::bitset<16> msr;
    std::bitset<16> mer;
    std::bitset<16> der;
    std::bitset<16> der2;
    std::bitset<16> cer;

    std::int8_t modesOfOperation {0};

    DriveState driveState {DriveState::NOT_READY_TO_SWITCH_ON};

    bool configuredOnce {false};

    // read/write with atomic access

    std::atomic<std::int16_t> lastCurrentRead {0};

    std::atomic<yarp::conf::vocab32_t> actualControlMode {0};
    std::atomic<yarp::conf::vocab32_t> requestedcontrolMode {0};

    std::atomic<double> tr {0.0};
    std::atomic<double> k {0.0};
    std::atomic<int> encoderPulses {0};

    std::atomic<double> maxVel {0.0};
    std::atomic<double> min {0.0};
    std::atomic<double> max {0.0};
    std::atomic<double> refSpeed {0.0};
    std::atomic<double> refAcceleration {0.0};

    std::atomic<double> lastHeartbeat {0.0};
    std::atomic<std::uint8_t> lastNmtState {0};
    std::atomic<std::uint16_t> lastFaultCode {0};
    std::atomic<const char *> lastFaultMessage;

    std::atomic<limit_switch> limitSwitchState {INACTIVE};

    // read only after initial configuration, conceptually immutable

    yarp::conf::vocab32_t initialControlMode {0};
    yarp::conf::vocab32_t jointType {0};

    PdoConfiguration tpdo1Conf;
    PdoConfiguration tpdo2Conf;
    PdoConfiguration tpdo3Conf;

    const TechnosoftIpos_ParamsParser & params;

private:

    constexpr static auto ret_not_ok = yarp::dev::ReturnValue::return_code::return_value_error_not_implemented_by_device;

    //! Make sure stored variables actually make sense.
    static bool validateInitialState(const TechnosoftIpos_ParamsParser & params, const std::string & id);

    void interpretMsr(std::uint16_t msr);
    void interpretMer(std::uint16_t mer);
    void interpretDer(std::uint16_t der);
    void interpretDer2(std::uint16_t der2);
    void interpretCer(std::uint16_t cer);
    void interpretStatusword(std::uint16_t statusword);

    void handleTpdo1(std::uint16_t statusword, std::uint16_t msr, std::int8_t modesOfOperation);
    void handleTpdo2(std::uint16_t mer, std::uint16_t der);
    void handleTpdo3(std::int32_t position, std::int16_t current);
    void handleEmcy(EmcyConsumer::code_t code, std::uint8_t reg, const std::uint8_t * msef);
    void handleNmt(NmtState state);

    bool monitorWorker(const yarp::os::YarpTimerEvent & event);

    bool setPosLimitRaw(double limit, bool isMin);
    bool getPosLimitRaw(double * limit, bool isMin);

    yarp::dev::PolyDriver externalEncoderDevice;
    yarp::dev::IEncodersTimedRaw * iEncodersTimedRawExternal {nullptr};
    roboticslab::ICanBusSharer * iExternalEncoderCanBusSharer {nullptr};

    yarp::os::Timer * monitorThread {nullptr};
    roboticslab::ICanSenderDelegate * sender {nullptr};
};

} // namespace roboticslab

#endif // __TECHNOSOFT_IPOS_BASE_HPP__
