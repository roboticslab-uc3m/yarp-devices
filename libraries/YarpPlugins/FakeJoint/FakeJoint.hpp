// -*- mode:C++; tab-width:4; c-basic-offset:4; indent-tabs-mode:nil -*-

#ifndef __FAKE_JOINT_HPP__
#define __FAKE_JOINT_HPP__

#include <string>

#include <yarp/os/SystemClock.h>
#include <yarp/dev/ControlBoardInterfaces.h>

#include "ICanBusSharer.hpp"
#include "FakeJoint_ParamsParser.h"

constexpr auto JOINT_TYPE = yarp::dev::JointTypeEnum::VOCAB_JOINTTYPE_REVOLUTE; // yarpmotorgui can't handle VOCAB_JOINTTYPE_UNKNOWN

/**
 * @ingroup YarpPlugins
 * @defgroup FakeJoint
 * @brief Contains FakeJoint.
 */

/**
 * @ingroup FakeJoint
 * @brief Implementation for a fake joint (instant movement) as a single CAN bus joint (control board raw interfaces).
 */
class FakeJoint : public yarp::dev::DeviceDriver,
                  public yarp::dev::IAmplifierControlRaw,
                  public yarp::dev::IAxisInfoRaw,
                  public yarp::dev::IControlCalibrationRaw,
                  public yarp::dev::IControlLimitsRaw,
                  public yarp::dev::IControlModeRaw,
                  public yarp::dev::ICurrentControlRaw,
                  public yarp::dev::IEncodersTimedRaw,
                  public yarp::dev::IImpedanceControlRaw,
                  public yarp::dev::IInteractionModeRaw,
                  public yarp::dev::IMotorRaw,
                  public yarp::dev::IMotorEncodersRaw,
                  public yarp::dev::IPidControlRaw,
                  public yarp::dev::IPositionControlRaw,
                  public yarp::dev::IPositionDirectRaw,
                  public yarp::dev::IPWMControlRaw,
                  public yarp::dev::IRemoteVariablesRaw,
                  public yarp::dev::ITorqueControlRaw,
                  public yarp::dev::IVelocityControlRaw,
                  public roboticslab::ICanBusSharer,
                  public FakeJoint_ParamsParser
{
public:
    //  --------- DeviceDriver declarations. Implementation in DeviceDriverImpl.cpp ---------

    bool open(yarp::os::Searchable & config) override;

    bool close() override
    { return true; }

    //  --------- ICanBusSharer declarations ---------

    unsigned int getId() override
    { return 0; }
    bool notifyMessage(const roboticslab::can_message & message) override
    { return true; }
    bool initialize() override
    { return true; }
    bool finalize() override
    { return true; }
    bool registerSender(roboticslab::ICanSenderDelegate * sender) override
    { return true; }
    bool synchronize(double timestamp) override
    { return true; }

    //  --------- IAmplifierControlRaw declarations ---------

    yarp::dev::ReturnValue enableAmpRaw(int j) override
    { return ret_ok; }
    yarp::dev::ReturnValue disableAmpRaw(int j) override
    { return ret_ok; }
    yarp::dev::ReturnValue getAmpStatusRaw(int j, int * v) override
    { *v = 0; return ret_ok; }
    yarp::dev::ReturnValue getAmpStatusRaw(int * st) override
    { *st = 0; return ret_ok; }
    yarp::dev::ReturnValue getMaxCurrentRaw(int j, double * v) override
    { *v = 0.0; return ret_ok; }
    yarp::dev::ReturnValue setMaxCurrentRaw(int j, double v) override
    { return ret_ok; }
    yarp::dev::ReturnValue getNominalCurrentRaw(int m, double * val) override
    { *val = 0.0; return ret_ok; }
    yarp::dev::ReturnValue setNominalCurrentRaw(int m, double val) override
    { return ret_ok; }
    yarp::dev::ReturnValue getPeakCurrentRaw(int m, double * val) override
    { *val = 0.0; return ret_ok; }
    yarp::dev::ReturnValue setPeakCurrentRaw(int m, double val) override
    { return ret_ok; }
    yarp::dev::ReturnValue getPWMRaw(int j, double * val) override
    { *val = 0.0; return ret_ok; }
    yarp::dev::ReturnValue getPWMLimitRaw(int j, double * val) override
    { *val = 0.0; return ret_ok; }
    yarp::dev::ReturnValue setPWMLimitRaw(int j, double val) override
    { return ret_ok; }
    yarp::dev::ReturnValue getPowerSupplyVoltageRaw(int j, double * val) override
    { *val = 0.0; return ret_ok; }

    //  --------- IAxisInfoRaw declarations ---------

    yarp::dev::ReturnValue getAxisNameRaw(int axis, std::string & name) override
    {  name = m_jointName; return ret_ok; }
    yarp::dev::ReturnValue getJointTypeRaw(int axis, yarp::dev::JointTypeEnum & type) override
    { type = JOINT_TYPE; return ret_ok; }

    //  --------- IControlCalibrationRaw declarations ---------

    yarp::dev::ReturnValue calibrateAxisWithParamsRaw(int axis, unsigned int type, double p1, double p2, double p3) override
    { return ret_ok; }
    yarp::dev::ReturnValue setCalibrationParametersRaw(int axis, const yarp::dev::CalibrationParameters & params) override
    { return ret_ok; }
    yarp::dev::ReturnValue calibrationDoneRaw(int j) override
    { return ret_ok; }

    //  --------- IControlLimitsRaw declarations ---------

    yarp::dev::ReturnValue setPosLimitsRaw(int axis, double min, double max) override
    { return ret_ok; }
    yarp::dev::ReturnValue getPosLimitsRaw(int axis, double * min, double * max) override
    { *min = *max = 0.0; return ret_ok; }
    yarp::dev::ReturnValue setVelLimitsRaw(int axis, double min, double max) override
    { return ret_ok; }
    yarp::dev::ReturnValue getVelLimitsRaw(int axis, double * min, double * max) override
    { *min = *max = 0.0; return ret_ok; }

    //  --------- IControlModeRaw declarations ---------

    yarp::dev::ReturnValue getAvailableControlModesRaw(int j, std::vector<yarp::dev::SelectableControlModeEnum> & avail) override
    { using t = yarp::dev::SelectableControlModeEnum;
      avail = {t::VOCAB_CM_IDLE, t::VOCAB_CM_TORQUE, t::VOCAB_CM_POSITION, t::VOCAB_CM_POSITION_DIRECT, t::VOCAB_CM_VELOCITY,
               t::VOCAB_CM_VELOCITY_DIRECT, t::VOCAB_CM_CURRENT, t::VOCAB_CM_PWM, t::VOCAB_CM_MIXED, t::VOCAB_CM_FORCE_IDLE};
      return ret_ok; }
    yarp::dev::ReturnValue getControlModeRaw(int j, yarp::dev::ControlModeEnum & mode) override
    { mode = controlMode; return ret_ok; }
    yarp::dev::ReturnValue getControlModesRaw(std::vector<yarp::dev::ControlModeEnum> & modes) override
    { return getControlModeRaw(0, modes[0]); }
    yarp::dev::ReturnValue getControlModesRaw(const std::vector<int> & joints, std::vector<yarp::dev::ControlModeEnum> & modes) override
    { return getControlModeRaw(0, modes[0]); }
    yarp::dev::ReturnValue setControlModeRaw(int j, yarp::dev::SelectableControlModeEnum mode) override
    { controlMode = static_cast<yarp::dev::ControlModeEnum>(mode); return ret_ok; }
    yarp::dev::ReturnValue setControlModesRaw(const std::vector<yarp::dev::SelectableControlModeEnum> & modes) override
    { return setControlModeRaw(0, modes[0]); }
    yarp::dev::ReturnValue setControlModesRaw(const std::vector<int> & joints, const std::vector<yarp::dev::SelectableControlModeEnum> & modes) override
    { return setControlModeRaw(0, modes[0]); }

    //  --------- ICurrentControlRaw declarations ---------

    yarp::dev::ReturnValue getCurrentRaw(int m, double * curr) override
    { *curr = 0.0; return ret_ok; }
    yarp::dev::ReturnValue getCurrentsRaw(double * currs) override
    { return getCurrentRaw(0, &currs[0]); }
    yarp::dev::ReturnValue getCurrentRangeRaw(int m, double * min, double * max) override
    { *min = *max = 0.0; return ret_ok; }
    yarp::dev::ReturnValue getCurrentRangesRaw(double * mins, double * maxs) override
    { return getCurrentRangeRaw(0, &mins[0], &maxs[0]); }
    yarp::dev::ReturnValue setRefCurrentRaw(int m, double curr) override
    { return ret_ok; }
    yarp::dev::ReturnValue setRefCurrentsRaw(const double * currs) override
    { return ret_ok; }
    yarp::dev::ReturnValue setRefCurrentsRaw(int n_motor, const int * motors, const double * currs) override
    { return ret_ok; }
    yarp::dev::ReturnValue getRefCurrentRaw(int m, double * curr) override
    { *curr = 0.0; return ret_ok; }
    yarp::dev::ReturnValue getRefCurrentsRaw(double * currs) override
    { return getRefCurrentRaw(0, &currs[0]); }

    //  ---------- IEncodersRaw declarations ----------.

    yarp::dev::ReturnValue getAxes(std::size_t & ax) override
    { ax = 1; return ret_ok; }
    yarp::dev::ReturnValue resetEncoderRaw(int j) override
    { return ret_ok; }
    yarp::dev::ReturnValue resetEncodersRaw() override
    { return ret_ok; }
    yarp::dev::ReturnValue setEncoderRaw(int j, double val) override
    { return ret_ok; }
    yarp::dev::ReturnValue setEncodersRaw(const double * vals) override
    { return ret_ok; }
    yarp::dev::ReturnValue getEncoderRaw(int j, double * v) override
    { *v = 0.0; return ret_ok; }
    yarp::dev::ReturnValue getEncodersRaw(double * encs) override
    { return getEncoderRaw(0, &encs[0]); }
    yarp::dev::ReturnValue getEncoderSpeedRaw(int j, double * spd) override
    { *spd = 0.0; return ret_ok; }
    yarp::dev::ReturnValue getEncoderSpeedsRaw(double * spds) override
    { return getEncoderRaw(0, &spds[0]); }
    yarp::dev::ReturnValue getEncoderAccelerationRaw(int j, double * acc) override
    { *acc = 0.0; return ret_ok; }
    yarp::dev::ReturnValue getEncoderAccelerationsRaw(double * accs) override
    { return getEncoderAccelerationRaw(0, &accs[0]); }

    //  ---------- IEncodersTimedRaw declarations ----------

    yarp::dev::ReturnValue getEncoderTimedRaw(int j, double * enc, double * time) override
    { *enc = 0.0; *time = yarp::os::SystemClock::nowSystem(); return ret_ok; }
    yarp::dev::ReturnValue getEncodersTimedRaw(double * encs, double * times) override
    { return getEncoderTimedRaw(0, &encs[0], &times[0]); }

    //  --------- IImpedanceControlRaw declarations ---------

    yarp::dev::ReturnValue getImpedanceRaw(int j, double * stiffness, double * damping) override
    { *stiffness = *damping = 0.0; return ret_ok; }
    yarp::dev::ReturnValue setImpedanceRaw(int j, double stiffness, double damping) override
    { return ret_ok; }
    yarp::dev::ReturnValue setImpedanceOffsetRaw(int j, double offset) override
    { return ret_ok; }
    yarp::dev::ReturnValue getImpedanceOffsetRaw(int j, double * offset) override
    { *offset = 0.0; return ret_ok; }
    yarp::dev::ReturnValue getCurrentImpedanceLimitRaw(int j, double * min_stiff, double * max_stiff, double * min_damp, double * max_damp) override
    { *min_stiff = *max_stiff = *min_damp = *max_damp = 0.0; return ret_ok; }

    // ------- IInteractionModeRaw declarations -------

    yarp::dev::ReturnValue getInteractionModeRaw(int axis, yarp::dev::InteractionModeEnum & mode) override
    { mode = interactionMode; return ret_ok; }
    yarp::dev::ReturnValue getInteractionModesRaw(std::vector<yarp::dev::InteractionModeEnum> & modes) override
    { return getInteractionModeRaw(0, modes[0]); }
    yarp::dev::ReturnValue getInteractionModesRaw(const std::vector<int> & joints, std::vector<yarp::dev::InteractionModeEnum> & modes) override
    { return getInteractionModeRaw(0, modes[0]); }
    yarp::dev::ReturnValue setInteractionModeRaw(int axis, yarp::dev::InteractionModeEnum mode) override
    { interactionMode = mode; return ret_ok; }
    yarp::dev::ReturnValue setInteractionModesRaw(const std::vector<yarp::dev::InteractionModeEnum> & modes) override
    { return ret_ok; }
    yarp::dev::ReturnValue setInteractionModesRaw(const std::vector<int> & joints, const std::vector<yarp::dev::InteractionModeEnum> & modes) override
    { return ret_ok; }

    //  --------- IMotorRaw declarations ---------

    yarp::dev::ReturnValue getNumberOfMotorsRaw(int * num) override
    { std::size_t ax; auto ret = getAxes(ax); *num = static_cast<int>(ax); return ret; }
    yarp::dev::ReturnValue getTemperatureRaw(int m, double * val) override
    { *val = 0.0; return ret_ok; }
    yarp::dev::ReturnValue getTemperaturesRaw(double * vals) override
    { return getTemperatureRaw(0, &vals[0]); }
    yarp::dev::ReturnValue getTemperatureLimitRaw(int m, double * temp) override
    { *temp = 0.0; return ret_ok; }
    yarp::dev::ReturnValue setTemperatureLimitRaw(int m, double temp) override
    { return ret_ok; }
    yarp::dev::ReturnValue getGearboxRatioRaw(int m, double * val) override
    { *val = 0.0; return ret_ok; }
    yarp::dev::ReturnValue setGearboxRatioRaw(int m, double val) override
    { return ret_ok; }

    //  --------- IMotorEncodersRaw declarations ---------

    yarp::dev::ReturnValue getNumberOfMotorEncodersRaw(int * num) override
    { std::size_t ax; auto ret = getAxes(ax); *num = static_cast<int>(ax); return ret; }
    yarp::dev::ReturnValue resetMotorEncoderRaw(int m) override
    { return ret_ok; }
    yarp::dev::ReturnValue resetMotorEncodersRaw() override
    { return ret_ok; }
    yarp::dev::ReturnValue setMotorEncoderCountsPerRevolutionRaw(int m, double cpr) override
    { return ret_ok; }
    yarp::dev::ReturnValue getMotorEncoderCountsPerRevolutionRaw(int m, double * cpr) override
    { *cpr = 0.0; return ret_ok; }
    yarp::dev::ReturnValue setMotorEncoderRaw(int m, double val) override
    { return ret_ok; }
    yarp::dev::ReturnValue setMotorEncodersRaw(const double * vals) override
    { return ret_ok; }
    yarp::dev::ReturnValue getMotorEncoderRaw(int m, double * v) override
    { *v = 0.0; return ret_ok; }
    yarp::dev::ReturnValue getMotorEncodersRaw(double * encs) override
    { return getMotorEncoderRaw(0, &encs[0]); }
    yarp::dev::ReturnValue getMotorEncoderTimedRaw(int m, double * enc, double * stamp) override
    { *enc = 0.0; *stamp = yarp::os::SystemClock::nowSystem(); return ret_ok; }
    yarp::dev::ReturnValue getMotorEncodersTimedRaw(double * encs, double * stamps) override
    { return getMotorEncoderTimedRaw(0, &encs[0], &stamps[0]); }
    yarp::dev::ReturnValue getMotorEncoderSpeedRaw(int m, double * sp) override
    { *sp = 0.0; return ret_ok; }
    yarp::dev::ReturnValue getMotorEncoderSpeedsRaw(double *spds) override
    { return getMotorEncoderSpeedRaw(0, &spds[0]); }
    yarp::dev::ReturnValue getMotorEncoderAccelerationRaw(int m, double * acc) override
    { *acc = 0.0; return ret_ok; }
    yarp::dev::ReturnValue getMotorEncoderAccelerationsRaw(double * accs) override
    { return getMotorEncoderAccelerationRaw(0, &accs[0]); }

    //  --------- IPidControlRaw declarations ---------

    yarp::dev::ReturnValue getAvailablePidsRaw(int j, std::vector<yarp::dev::PidControlTypeEnum> & avail) override
    { /* too many to list them all here */ return ret_ok; }
    yarp::dev::ReturnValue setPidRaw(const yarp::dev::PidControlTypeEnum & pidtype, int j, const yarp::dev::Pid & pid) override
    { return ret_ok; }
    yarp::dev::ReturnValue setPidsRaw(const yarp::dev::PidControlTypeEnum & pidtype, const yarp::dev::Pid * pids) override
    { return ret_ok; }
    yarp::dev::ReturnValue setPidReferenceRaw(const yarp::dev::PidControlTypeEnum & pidtype, int j, double ref) override
    { return ret_ok; }
    yarp::dev::ReturnValue setPidReferencesRaw(const yarp::dev::PidControlTypeEnum & pidtype, const double * refs) override
    { return ret_ok; }
    yarp::dev::ReturnValue setPidErrorLimitRaw(const yarp::dev::PidControlTypeEnum & pidtype, int j, double limit) override
    { return ret_ok; }
    yarp::dev::ReturnValue setPidErrorLimitsRaw(const yarp::dev::PidControlTypeEnum & pidtype, const double * limits) override
    { return ret_ok; }
    yarp::dev::ReturnValue setPidOffsetRaw(const yarp::dev::PidControlTypeEnum & pidtype, int j, double v) override
    { return ret_ok; }
    yarp::dev::ReturnValue setPidFeedforwardRaw(const yarp::dev::PidControlTypeEnum & pidtype, int j, double v) override
    { return ret_ok; }
    yarp::dev::ReturnValue getPidErrorRaw(const yarp::dev::PidControlTypeEnum & pidtype, int j, double * err) override
    { *err = 0.0; return ret_ok; }
    yarp::dev::ReturnValue getPidErrorsRaw(const yarp::dev::PidControlTypeEnum & pidtype, double * errs) override
    { return getPidErrorRaw(pidtype, 0, &errs[0]); }
    yarp::dev::ReturnValue getPidOutputRaw(const yarp::dev::PidControlTypeEnum & pidtype, int j, double * out) override
    { *out = 0.0; return ret_ok; }
    yarp::dev::ReturnValue getPidOutputsRaw(const yarp::dev::PidControlTypeEnum & pidtype, double * outs) override
    { return getPidOutputRaw(pidtype, 0, &outs[0]); }
    yarp::dev::ReturnValue getPidRaw(const yarp::dev::PidControlTypeEnum & pidtype, int j, yarp::dev::Pid * pid) override
    { return ret_ok; }
    yarp::dev::ReturnValue getPidsRaw(const yarp::dev::PidControlTypeEnum & pidtype, yarp::dev::Pid * pids) override
    { return ret_ok; }
    yarp::dev::ReturnValue getPidReferenceRaw(const yarp::dev::PidControlTypeEnum & pidtype, int j, double * ref) override
    { *ref = 0.0; return ret_ok; }
    yarp::dev::ReturnValue getPidReferencesRaw(const yarp::dev::PidControlTypeEnum & pidtype, double * refs) override
    { return getPidReferenceRaw(pidtype, 0, &refs[0]); }
    yarp::dev::ReturnValue getPidErrorLimitRaw(const yarp::dev::PidControlTypeEnum & pidtype, int j, double * limit) override
    { *limit = 0.0; return ret_ok; }
    yarp::dev::ReturnValue getPidErrorLimitsRaw(const yarp::dev::PidControlTypeEnum & pidtype, double * limits) override
    { return getPidErrorLimitRaw(pidtype, 0, &limits[0]); }
    yarp::dev::ReturnValue resetPidRaw(const yarp::dev::PidControlTypeEnum & pidtype, int j) override
    { return ret_ok; }
    yarp::dev::ReturnValue disablePidRaw(const yarp::dev::PidControlTypeEnum & pidtype, int j) override
    { return ret_ok; }
    yarp::dev::ReturnValue enablePidRaw(const yarp::dev::PidControlTypeEnum & pidtype, int j) override
    { return ret_ok; }
    yarp::dev::ReturnValue getPidOffsetRaw(const yarp::dev::PidControlTypeEnum & pidtype, int j, double & v) override
    { v = 0.0; return ret_ok; }
    yarp::dev::ReturnValue getPidFeedforwardRaw(const yarp::dev::PidControlTypeEnum & pidtype, int j, double & v) override
    { return ret_ok; }
    yarp::dev::ReturnValue isPidEnabledRaw(const yarp::dev::PidControlTypeEnum & pidtype, int j, bool & enabled) override
    { enabled = true; return ret_ok; }
    yarp::dev::ReturnValue getPidExtraInfoRaw(const yarp::dev::PidControlTypeEnum & pidtype, int j, yarp::dev::PidExtraInfo & info) override
    { return ret_ok; }
    yarp::dev::ReturnValue getPidExtraInfosRaw(const yarp::dev::PidControlTypeEnum & pidtype, std::vector<yarp::dev::PidExtraInfo> & info) override
    { return ret_ok; }

    // ------- IPositionControlRaw declarations -------

    //yarp::dev::ReturnValue getAxesRaw(int * ax) override;
    yarp::dev::ReturnValue positionMoveRaw(int j, double ref) override
    { return ret_ok; }
    yarp::dev::ReturnValue positionMoveRaw(const double * refs) override
    { return ret_ok; }
    yarp::dev::ReturnValue positionMoveRaw(int n_joint, const int * joints, const double * refs) override
    { return ret_ok; }
    yarp::dev::ReturnValue relativeMoveRaw(int j, double delta) override
    { return ret_ok; }
    yarp::dev::ReturnValue relativeMoveRaw(const double * deltas) override
    { return ret_ok; }
    yarp::dev::ReturnValue relativeMoveRaw(int n_joint, const int * joints, const double * deltas) override
    { return ret_ok; }
    yarp::dev::ReturnValue checkMotionDoneRaw(int j, bool & flag) override
    { flag = true; return ret_ok; }
    yarp::dev::ReturnValue checkMotionDoneRaw(bool & flag) override
    { return checkMotionDoneRaw(0, flag); }
    yarp::dev::ReturnValue checkMotionDoneRaw(const std::vector<int> & joints, bool & flag) override
    { return checkMotionDoneRaw(0, flag); }
    yarp::dev::ReturnValue setTrajSpeedRaw(int j, double sp) override
    { return ret_ok; }
    yarp::dev::ReturnValue setTrajSpeedsRaw(const double * spds) override
    { return ret_ok; }
    yarp::dev::ReturnValue setTrajSpeedsRaw(int n_joint, const int * joints, const double * spds) override
    { return ret_ok; }
    yarp::dev::ReturnValue setTrajAccelerationRaw(int j, double acc) override
    { return ret_ok; }
    yarp::dev::ReturnValue setTrajAccelerationsRaw(const double * accs) override
    { return ret_ok; }
    yarp::dev::ReturnValue setTrajAccelerationsRaw(int n_joint, const int * joints, const double * accs) override
    { return ret_ok; }
    yarp::dev::ReturnValue getTrajSpeedRaw(int j, double * spd) override
    { *spd = 0.0; return ret_ok; }
    yarp::dev::ReturnValue getTrajSpeedsRaw(double * spds) override
    { return getTrajSpeedRaw(0, &spds[0]); }
    yarp::dev::ReturnValue getTrajSpeedsRaw(int n_joint, const int * joints, double * spds) override
    { return getTrajSpeedRaw(0, &spds[0]); }
    yarp::dev::ReturnValue getTrajAccelerationRaw(int j, double * acc) override
    { *acc = 0.0; return ret_ok; }
    yarp::dev::ReturnValue getTrajAccelerationsRaw(double * accs) override
    { return getTrajAccelerationRaw(0, &accs[0]); }
    yarp::dev::ReturnValue getTrajAccelerationsRaw(int n_joint, const int * joints, double * accs) override
    { return getTrajAccelerationRaw(0, &accs[0]); }
    yarp::dev::ReturnValue stopRaw(int j) override
    { return ret_ok; }
    yarp::dev::ReturnValue stopRaw() override
    { return ret_ok; }
    yarp::dev::ReturnValue stopRaw(int n_joint, const int *joints) override
    { return ret_ok; }
    yarp::dev::ReturnValue getTargetPositionRaw(int joint, double * ref) override
    { *ref = 0.0; return ret_ok; }
    yarp::dev::ReturnValue getTargetPositionsRaw(double * refs) override
    { return getTargetPositionRaw(0, &refs[0]); }
    yarp::dev::ReturnValue getTargetPositionsRaw(int n_joint, const int * joints, double * refs) override
    { return getTargetPositionRaw(0, &refs[0]); }

    // ------- IPositionDirectRaw declarations -------

    yarp::dev::ReturnValue setPositionRaw(int j, double ref) override
    { return ret_ok; }
    yarp::dev::ReturnValue setPositionsRaw(const double * refs) override
    { return ret_ok; }
    yarp::dev::ReturnValue setPositionsRaw(int n_joint, const int * joints, const double * refs) override
    { return ret_ok; }
    yarp::dev::ReturnValue getRefPositionRaw(int joint, double * ref) override
    { *ref = 0.0; return ret_ok; }
    yarp::dev::ReturnValue getRefPositionsRaw(double * refs) override
    { return getRefPositionRaw(0, &refs[0]); }
    yarp::dev::ReturnValue getRefPositionsRaw(int n_joint, const int * joints, double * refs) override
    { return getRefPositionRaw(0, &refs[0]); }

    //  --------- IPWMControl declarations ---------

    yarp::dev::ReturnValue setRefDutyCycleRaw(int m, double ref) override
    { return ret_ok; }
    yarp::dev::ReturnValue setRefDutyCyclesRaw(const double * refs) override
    { return ret_ok; }
    yarp::dev::ReturnValue getRefDutyCycleRaw(int m, double * ref) override
    { *ref = 0.0; return ret_ok; }
    yarp::dev::ReturnValue getRefDutyCyclesRaw(double * refs) override
    { return getRefDutyCycleRaw(0, &refs[0]); }
    yarp::dev::ReturnValue getDutyCycleRaw(int m, double * val) override
    { *val = 0.0; return ret_ok; }
    yarp::dev::ReturnValue getDutyCyclesRaw(double * vals) override
    { return getDutyCycleRaw(0, &vals[0]); }

    // ------- IRemoteVariablesRaw declarations -------

    yarp::dev::ReturnValue getRemoteVariableRaw(std::string key, yarp::os::Bottle & val) override
    { return ret_ok; }
    yarp::dev::ReturnValue setRemoteVariableRaw(std::string key, const yarp::os::Bottle & val) override
    { return ret_ok; }
    yarp::dev::ReturnValue getRemoteVariablesListRaw(yarp::os::Bottle * listOfKeys) override
    { return ret_ok; }

    // -------- ITorqueControlRaw declarations --------

    yarp::dev::ReturnValue getRefTorqueRaw(int j, double * t) override
    { *t = 0.0; return ret_ok; }
    yarp::dev::ReturnValue getRefTorquesRaw(double * t) override
    { return getRefTorqueRaw(0, &t[0]); }
    yarp::dev::ReturnValue setRefTorqueRaw(int j, double t) override
    { return ret_ok; }
    yarp::dev::ReturnValue setRefTorquesRaw(const double * t) override
    { return ret_ok; }
    yarp::dev::ReturnValue setRefTorquesRaw(int n_joint, const int * joints, const double * t) override
    { return ret_ok; }
    yarp::dev::ReturnValue getMotorTorqueParamsRaw(int j, yarp::dev::MotorTorqueParameters * params) override
    { return ret_ok; }
    yarp::dev::ReturnValue setMotorTorqueParamsRaw(int j, const yarp::dev::MotorTorqueParameters params) override
    { return ret_ok; }
    yarp::dev::ReturnValue getTorqueRaw(int j, double * t) override
    { *t = 0.0; return ret_ok; }
    yarp::dev::ReturnValue getTorquesRaw(double * t) override
    { return getTorqueRaw(0, &t[0]); }
    yarp::dev::ReturnValue getTorqueRangeRaw(int j, double * min, double * max) override
    { *min = *max = 0.0; return ret_ok; }
    yarp::dev::ReturnValue getTorqueRangesRaw(double * mins, double * maxs) override
    { return getTorqueRangeRaw(0, &mins[0], &maxs[0]); }

    //  --------- IVelocityControl declarations ---------

    yarp::dev::ReturnValue velocityMoveRaw(int j, double spd) override
    { return ret_ok; }
    yarp::dev::ReturnValue velocityMoveRaw(const double * spds) override
    { return ret_ok; }
    yarp::dev::ReturnValue velocityMoveRaw(int n_joint, const int * joints, const double * spds) override
    { return ret_ok; }
    yarp::dev::ReturnValue getTargetVelocityRaw(int joint, double * vel) override
    { *vel = 0.0; return ret_ok; }
    yarp::dev::ReturnValue getTargetVelocitiesRaw(double * vels) override
    { return getTargetVelocityRaw(0, &vels[0]); }
    yarp::dev::ReturnValue getTargetVelocitiesRaw(int n_joint, const int * joints, double * vels) override
    { return getTargetVelocityRaw(0, &vels[0]); }

private:
    constexpr static auto ret_ok = yarp::dev::ReturnValue::return_code::return_value_ok;

    yarp::dev::ControlModeEnum controlMode {VOCAB_CM_CONFIGURED};
    yarp::dev::InteractionModeEnum interactionMode {yarp::dev::VOCAB_IM_UNKNOWN};
};

#endif // __FAKE_JOINT_HPP__
