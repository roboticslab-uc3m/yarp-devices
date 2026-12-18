// -*- mode:C++; tab-width:4; c-basic-offset:4; indent-tabs-mode:nil -*-

#ifndef __TECHNOSOFT_IPOS_HPP__
#define __TECHNOSOFT_IPOS_HPP__

#include "TechnosoftIposBase.hpp"

#include "TechnosoftIpos_ParamsParser.h"

/**
 * @ingroup YarpPlugins
 * @defgroup TechnosoftIpos
 * @brief Contains TechnosoftIpos.
 */

/**
 * @ingroup TechnosoftIpos
 * @brief Implementation for the Technosoft iPOS as a single CAN bus joint (control board raw interfaces).
 */
class TechnosoftIpos : public yarp::dev::DeviceDriver,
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
                       public roboticslab::ICanBusSharer,
                       public TechnosoftIpos_ParamsParser
{
public:

    //  --------- DeviceDriver declarations. Implementation in DeviceDriverImpl.cpp ---------

    bool open(yarp::os::Searchable & config) override;
    bool close() override;

    std::string id() const override
    { return impl->id(); }

    //  --------- ICanBusSharer declarations. Implementation in ICanBusSharerImpl.cpp ---------

    unsigned int getId() override
    { return impl->getId(); }

    std::vector<unsigned int> getAdditionalIds() override
    { return impl->getAdditionalIds(); }

    bool notifyMessage(const roboticslab::can_message & message) override
    { return impl->notifyMessage(message); }

    bool initialize() override
    { return impl->initialize(); }

    bool finalize() override
    { return impl->finalize(); }

    bool registerSender(roboticslab::ICanSenderDelegate * sender) override
    { return impl->registerSender(sender); }

    bool synchronize(double timestamp) override
    { return impl->synchronize(timestamp); }

    //  --------- IAxisInfoRaw declarations. Implementation in IAxisInfoRawImpl.cpp ---------

    yarp::dev::ReturnValue getAxisNameRaw(int axis, std::string & name) override
    { return impl->getAxisNameRaw(axis, name); }

    yarp::dev::ReturnValue getJointTypeRaw(int axis, yarp::dev::JointTypeEnum & type) override
    { return impl->getJointTypeRaw(axis, type); }

    //  --------- IControlLimitsRaw declarations. Implementation in IControlLimitsRawImpl.cpp ---------

    yarp::dev::ReturnValue setPosLimitsRaw(int axis, double min, double max) override
    { return impl->setPosLimitsRaw(axis, min, max); }

    yarp::dev::ReturnValue getPosLimitsRaw(int axis, double * min, double * max) override
    { return impl->getPosLimitsRaw(axis, min, max); }

    yarp::dev::ReturnValue setVelLimitsRaw(int axis, double min, double max) override
    { return impl->setVelLimitsRaw(axis, min, max); }

    yarp::dev::ReturnValue getVelLimitsRaw(int axis, double * min, double * max) override
    { return impl->getVelLimitsRaw(axis, min, max); }

    //  --------- IControlModeRaw declarations. Implementation in IControlModeRawImpl.cpp ---------

    yarp::dev::ReturnValue getAvailableControlModesRaw(int j, std::vector<yarp::dev::SelectableControlModeEnum> & avail) override
    { return impl->getAvailableControlModesRaw(j, avail); }

    yarp::dev::ReturnValue getControlModeRaw(int j, yarp::dev::ControlModeEnum & mode) override
    { return impl->getControlModeRaw(j, mode); }

    yarp::dev::ReturnValue getControlModesRaw(std::vector<yarp::dev::ControlModeEnum> & modes) override
    { return impl->getControlModesRaw(modes); }

    yarp::dev::ReturnValue getControlModesRaw(const std::vector<int> & joints, std::vector<yarp::dev::ControlModeEnum> & modes) override
    { return impl->getControlModesRaw(joints, modes); }

    yarp::dev::ReturnValue setControlModeRaw(int j, yarp::dev::SelectableControlModeEnum mode) override
    { return impl->setControlModeRaw(j, mode); }

    yarp::dev::ReturnValue setControlModesRaw(const std::vector<yarp::dev::SelectableControlModeEnum> & modes) override
    { return impl->setControlModesRaw(modes); }

    yarp::dev::ReturnValue setControlModesRaw(const std::vector<int> & joints, const std::vector<yarp::dev::SelectableControlModeEnum> & modes) override
    { return impl->setControlModesRaw(joints, modes); }

    //  --------- ICurrentControlRaw declarations. Implementation in ICurrentControlRawImpl.cpp ---------

    //bool getNumberOfMotorsRaw(int * number) override;

    yarp::dev::ReturnValue getCurrentRaw(int m, double * curr) override
    { return impl->getCurrentRaw(m, curr); }

    yarp::dev::ReturnValue getCurrentsRaw(double * currs) override
    { return impl->getCurrentsRaw(currs); }

    yarp::dev::ReturnValue getCurrentRangeRaw(int m, double * min, double * max) override
    { return impl->getCurrentRangeRaw(m, min, max); }

    yarp::dev::ReturnValue getCurrentRangesRaw(double * min, double * max) override
    { return impl->getCurrentRangesRaw(min, max); }

    yarp::dev::ReturnValue setRefCurrentRaw(int m, double curr) override
    { return impl->setRefCurrentRaw(m, curr); }

    yarp::dev::ReturnValue setRefCurrentsRaw(const double * currs) override
    { return impl->setRefCurrentsRaw(currs); }

    yarp::dev::ReturnValue setRefCurrentsRaw(int n_motor, const int * motors, const double * currs) override
    { return impl->setRefCurrentsRaw(n_motor, motors, currs); }

    yarp::dev::ReturnValue getRefCurrentRaw(int m, double * curr) override
    { return impl->getRefCurrentRaw(m, curr); }

    yarp::dev::ReturnValue getRefCurrentsRaw(double * currs) override
    { return impl->getRefCurrentsRaw(currs); }

    //  ---------- IEncodersRaw declarations. Implementation in IEncodersRawImpl.cpp ----------

    yarp::dev::ReturnValue getAxes(std::size_t & ax) override
    { return impl->getAxes(ax); }

    yarp::dev::ReturnValue resetEncoderRaw(int j) override
    { return impl->resetEncoderRaw(j); }

    yarp::dev::ReturnValue resetEncodersRaw() override
    { return impl->resetEncodersRaw(); }

    yarp::dev::ReturnValue setEncoderRaw(int j, double val) override
    { return impl->setEncoderRaw(j, val); }

    yarp::dev::ReturnValue setEncodersRaw(const double * vals) override
    { return impl->setEncodersRaw(vals); }

    yarp::dev::ReturnValue getEncoderRaw(int j, double * v) override
    { return impl->getEncoderRaw(j, v); }

    yarp::dev::ReturnValue getEncodersRaw(double * encs) override
    { return impl->getEncodersRaw(encs); }

    yarp::dev::ReturnValue getEncoderSpeedRaw(int j, double * sp) override
    { return impl->getEncoderSpeedRaw(j, sp); }

    yarp::dev::ReturnValue getEncoderSpeedsRaw(double * spds) override
    { return impl->getEncoderSpeedsRaw(spds); }

    yarp::dev::ReturnValue getEncoderAccelerationRaw(int j, double * spds) override
    { return impl->getEncoderAccelerationRaw(j, spds); }

    yarp::dev::ReturnValue getEncoderAccelerationsRaw(double * accs) override
    { return impl->getEncoderAccelerationsRaw(accs); }

    //  ---------- IEncodersTimedRaw declarations. Implementation in IEncodersRawImpl.cpp ----------

    yarp::dev::ReturnValue getEncoderTimedRaw(int j, double * encs, double * time) override
    { return impl->getEncoderTimedRaw(j, encs, time); }

    yarp::dev::ReturnValue getEncodersTimedRaw(double * encs, double * time) override
    { return impl->getEncodersTimedRaw(encs, time); }

    //  ---------- IImpedanceControlRaw declarations. Implementation in IImpedanceControlRawImpl.cpp ----------

    //bool getAxes(int * ax) override;

    yarp::dev::ReturnValue getImpedanceRaw(int j, double * stiffness, double * damping) override
    { return impl->getImpedanceRaw(j, stiffness, damping); }

    yarp::dev::ReturnValue setImpedanceRaw(int j, double stiffness, double damping) override
    { return impl->setImpedanceRaw(j, stiffness, damping); }

    yarp::dev::ReturnValue setImpedanceOffsetRaw(int j, double offset) override
    { return impl->setImpedanceOffsetRaw(j, offset); }

    yarp::dev::ReturnValue getImpedanceOffsetRaw(int j, double * offset) override
    { return impl->getImpedanceOffsetRaw(j, offset); }

    yarp::dev::ReturnValue getCurrentImpedanceLimitRaw(int j, double * min_stiff, double * max_stiff, double * min_damp, double * max_damp) override
    { return impl->getCurrentImpedanceLimitRaw(j, min_stiff, max_stiff, min_damp, max_damp); }

    //  ---------- IInteractionModeRaw declarations. Implementation in IInteractionModeRawImpl.cpp ----------

    yarp::dev::ReturnValue getInteractionModeRaw(int axis, yarp::dev::InteractionModeEnum & mode) override
    { return impl->getInteractionModeRaw(axis, mode); }

    yarp::dev::ReturnValue getInteractionModesRaw(std::vector<yarp::dev::InteractionModeEnum> & modes) override
    { return impl->getInteractionModesRaw(modes); }

    yarp::dev::ReturnValue getInteractionModesRaw(const std::vector<int> & joints, std::vector<yarp::dev::InteractionModeEnum> & modes) override
    { return impl->getInteractionModesRaw(joints, modes); }

    yarp::dev::ReturnValue setInteractionModeRaw(int axis, yarp::dev::InteractionModeEnum mode) override
    { return impl->setInteractionModeRaw(axis, mode); }

    yarp::dev::ReturnValue setInteractionModesRaw(const std::vector<yarp::dev::InteractionModeEnum> & modes) override
    { return impl->setInteractionModesRaw(modes); }

    yarp::dev::ReturnValue setInteractionModesRaw(const std::vector<int> & joints, const std::vector<yarp::dev::InteractionModeEnum> & modes) override
    { return impl->setInteractionModesRaw(joints, modes); }

    //  ---------- IJointFaultRaw declarations. Implementation in IJointFaultRawImpl.cpp ----------

    yarp::dev::ReturnValue getLastJointFaultRaw(int j, int & fault, std::string & message) override
    { return impl->getLastJointFaultRaw(j, fault, message); }

    //  --------- IMotorRaw declarations. Implementation in IMotorRawImpl.cpp ---------

    yarp::dev::ReturnValue getNumberOfMotorsRaw(int * num) override
    { return impl->getNumberOfMotorsRaw(num); }

    yarp::dev::ReturnValue getTemperatureRaw(int m, double * val) override
    { return impl->getTemperatureRaw(m, val); }

    yarp::dev::ReturnValue getTemperaturesRaw(double * vals) override
    { return impl->getTemperaturesRaw(vals); }

    yarp::dev::ReturnValue getTemperatureLimitRaw(int m, double * temp) override
    { return impl->getTemperatureLimitRaw(m, temp); }

    yarp::dev::ReturnValue setTemperatureLimitRaw(int m, double temp) override
    { return impl->setTemperatureLimitRaw(m, temp); }

    yarp::dev::ReturnValue getGearboxRatioRaw(int m, double * val) override
    { return impl->getGearboxRatioRaw(m, val); }

    yarp::dev::ReturnValue setGearboxRatioRaw(int m, double val) override
    { return impl->setGearboxRatioRaw(m, val); }

    //  --------- IMotorEncodersRaw declarations. Implementation in IMotorEncodersRawImpl.cpp ---------

    yarp::dev::ReturnValue getNumberOfMotorEncodersRaw(int * num) override
    { return impl->getNumberOfMotorEncodersRaw(num); }

    yarp::dev::ReturnValue resetMotorEncoderRaw(int m) override
    { return impl->resetMotorEncoderRaw(m); }

    yarp::dev::ReturnValue resetMotorEncodersRaw() override
    { return impl->resetMotorEncodersRaw(); }

    yarp::dev::ReturnValue setMotorEncoderCountsPerRevolutionRaw(int m, double cpr) override
    { return impl->setMotorEncoderCountsPerRevolutionRaw(m, cpr); }

    yarp::dev::ReturnValue getMotorEncoderCountsPerRevolutionRaw(int m, double * cpr) override
    { return impl->getMotorEncoderCountsPerRevolutionRaw(m, cpr); }

    yarp::dev::ReturnValue setMotorEncoderRaw(int m, double val) override
    { return impl->setMotorEncoderRaw(m, val); }

    yarp::dev::ReturnValue setMotorEncodersRaw(const double * vals) override
    { return impl->setMotorEncodersRaw(vals); }

    yarp::dev::ReturnValue getMotorEncoderRaw(int m, double * v) override
    { return impl->getMotorEncoderRaw(m, v); }

    yarp::dev::ReturnValue getMotorEncodersRaw(double * encs) override
    { return impl->getMotorEncodersRaw(encs); }

    yarp::dev::ReturnValue getMotorEncoderTimedRaw(int m, double * encs, double * stamp) override
    { return impl->getMotorEncoderTimedRaw(m, encs, stamp); }

    yarp::dev::ReturnValue getMotorEncodersTimedRaw(double * encs, double * stamps) override
    { return impl->getMotorEncodersTimedRaw(encs, stamps); }

    yarp::dev::ReturnValue getMotorEncoderSpeedRaw(int m, double * sp) override
    { return impl->getMotorEncoderSpeedRaw(m, sp); }

    yarp::dev::ReturnValue getMotorEncoderSpeedsRaw(double * spds) override
    { return impl->getMotorEncoderSpeedsRaw(spds); }

    yarp::dev::ReturnValue getMotorEncoderAccelerationRaw(int m, double * spds) override
    { return impl->getMotorEncoderAccelerationRaw(m, spds); }

    yarp::dev::ReturnValue getMotorEncoderAccelerationsRaw(double * vaccs) override
    { return impl->getMotorEncoderAccelerationsRaw(vaccs); }

    //  --------- IPidControlRaw declarations. Implementation in IPidControlRawImpl.cpp ---------

    yarp::dev::ReturnValue getAvailablePidsRaw(int j, std::vector<yarp::dev::PidControlTypeEnum> & avail) override
    { return impl->getAvailablePidsRaw(j, avail); }

    yarp::dev::ReturnValue setPidRaw(const yarp::dev::PidControlTypeEnum & pidtype, int j, const yarp::dev::Pid & pid) override
    { return impl->setPidRaw(pidtype, j, pid); }

    yarp::dev::ReturnValue setPidsRaw(const yarp::dev::PidControlTypeEnum & pidtype, const yarp::dev::Pid * pids) override
    { return impl->setPidsRaw(pidtype, pids); }

    yarp::dev::ReturnValue setPidReferenceRaw(const yarp::dev::PidControlTypeEnum & pidtype, int j, double ref) override
    { return impl->setPidReferenceRaw(pidtype, j, ref); }

    yarp::dev::ReturnValue setPidReferencesRaw(const yarp::dev::PidControlTypeEnum & pidtype, const double * refs) override
    { return impl->setPidReferencesRaw(pidtype, refs); }

    yarp::dev::ReturnValue setPidErrorLimitRaw(const yarp::dev::PidControlTypeEnum & pidtype, int j, double limit) override
    { return impl->setPidErrorLimitRaw(pidtype, j, limit); }

    yarp::dev::ReturnValue setPidErrorLimitsRaw(const yarp::dev::PidControlTypeEnum & pidtype, const double * limits) override
    { return impl->setPidErrorLimitsRaw(pidtype, limits); }

    yarp::dev::ReturnValue getPidErrorRaw(const yarp::dev::PidControlTypeEnum & pidtype, int j, double * err) override
    { return impl->getPidErrorRaw(pidtype, j, err); }

    yarp::dev::ReturnValue getPidErrorsRaw(const yarp::dev::PidControlTypeEnum & pidtype, double * errs) override
    { return impl->getPidErrorsRaw(pidtype, errs); }

    yarp::dev::ReturnValue getPidOutputRaw(const yarp::dev::PidControlTypeEnum & pidtype, int j, double * out) override
    { return impl->getPidOutputRaw(pidtype, j, out); }

    yarp::dev::ReturnValue getPidOutputsRaw(const yarp::dev::PidControlTypeEnum & pidtype, double * outs) override
    { return impl->getPidOutputsRaw(pidtype, outs); }

    yarp::dev::ReturnValue getPidRaw(const yarp::dev::PidControlTypeEnum & pidtype, int j, yarp::dev::Pid * pid) override
    { return impl->getPidRaw(pidtype, j, pid); }

    yarp::dev::ReturnValue getPidsRaw(const yarp::dev::PidControlTypeEnum & pidtype, yarp::dev::Pid * pids) override
    { return impl->getPidsRaw(pidtype, pids); }

    yarp::dev::ReturnValue getPidOffsetRaw(const yarp::dev::PidControlTypeEnum & pidtype, int j, double & v) override
    { return impl->getPidOffsetRaw(pidtype, j, v); }

    yarp::dev::ReturnValue getPidFeedforwardRaw(const yarp::dev::PidControlTypeEnum & pidtype, int j, double & v) override
    { return impl->getPidFeedforwardRaw(pidtype, j, v); }

    yarp::dev::ReturnValue getPidExtraInfoRaw(const yarp::dev::PidControlTypeEnum & pidtype, int j, yarp::dev::PidExtraInfo & info) override
    { return impl->getPidExtraInfoRaw(pidtype, j, info); }

    yarp::dev::ReturnValue getPidExtraInfosRaw(const yarp::dev::PidControlTypeEnum & pidtype, std::vector<yarp::dev::PidExtraInfo> & info) override
    { return impl->getPidExtraInfosRaw(pidtype, info); }

    yarp::dev::ReturnValue getPidReferenceRaw(const yarp::dev::PidControlTypeEnum & pidtype, int j, double * ref) override
    { return impl->getPidReferenceRaw(pidtype, j, ref); }

    yarp::dev::ReturnValue getPidReferencesRaw(const yarp::dev::PidControlTypeEnum & pidtype, double * refs) override
    { return impl->getPidReferencesRaw(pidtype, refs); }

    yarp::dev::ReturnValue getPidErrorLimitRaw(const yarp::dev::PidControlTypeEnum & pidtype, int j, double * limit) override
    { return impl->getPidErrorLimitRaw(pidtype, j, limit); }

    yarp::dev::ReturnValue getPidErrorLimitsRaw(const yarp::dev::PidControlTypeEnum & pidtype, double * limits) override
    { return impl->getPidErrorLimitsRaw(pidtype, limits); }

    yarp::dev::ReturnValue resetPidRaw(const yarp::dev::PidControlTypeEnum & pidtype, int j) override
    { return impl->resetPidRaw(pidtype, j); }

    yarp::dev::ReturnValue disablePidRaw(const yarp::dev::PidControlTypeEnum & pidtype, int j) override
    { return impl->disablePidRaw(pidtype, j); }

    yarp::dev::ReturnValue enablePidRaw(const yarp::dev::PidControlTypeEnum & pidtype, int j) override
    { return impl->enablePidRaw(pidtype, j); }

    yarp::dev::ReturnValue setPidOffsetRaw(const yarp::dev::PidControlTypeEnum & pidtype, int j, double v) override
    { return impl->setPidOffsetRaw(pidtype, j, v); }

    yarp::dev::ReturnValue setPidFeedforwardRaw(const yarp::dev::PidControlTypeEnum & pidtype, int j, double v) override
    { return impl->setPidFeedforwardRaw(pidtype, j, v); }

    yarp::dev::ReturnValue isPidEnabledRaw(const yarp::dev::PidControlTypeEnum & pidtype, int j, bool & enabled) override
    { return impl->isPidEnabledRaw(pidtype, j, enabled); }

    // ------- IPositionControlRaw declarations. Implementation in IPositionControlRawImpl.cpp -------

    yarp::dev::ReturnValue positionMoveRaw(int j, double ref) override
    { return impl->positionMoveRaw(j, ref); }

    yarp::dev::ReturnValue positionMoveRaw(const double * refs) override
    { return impl->positionMoveRaw(refs); }

    yarp::dev::ReturnValue positionMoveRaw(int n_joint, const int * joints, const double * refs) override
    { return impl->positionMoveRaw(n_joint, joints, refs); }

    yarp::dev::ReturnValue relativeMoveRaw(int j, double delta) override
    { return impl->relativeMoveRaw(j, delta); }

    yarp::dev::ReturnValue relativeMoveRaw(const double * deltas) override
    { return impl->relativeMoveRaw(deltas); }

    yarp::dev::ReturnValue relativeMoveRaw(int n_joint, const int * joints, const double * deltas) override
    { return impl->relativeMoveRaw(n_joint, joints, deltas); }

    yarp::dev::ReturnValue checkMotionDoneRaw(int j, bool & flag) override
    { return impl->checkMotionDoneRaw(j, flag); }

    yarp::dev::ReturnValue checkMotionDoneRaw(bool & flag) override
    { return impl->checkMotionDoneRaw(flag); }

    yarp::dev::ReturnValue checkMotionDoneRaw(const std::vector<int> & joints, bool & flag) override
    { return impl->checkMotionDoneRaw(joints, flag); }

    yarp::dev::ReturnValue setTrajSpeedRaw(int j, double sp) override
    { return impl->setTrajSpeedRaw(j, sp); }

    yarp::dev::ReturnValue setTrajSpeedsRaw(const double * spds) override
    { return impl->setTrajSpeedsRaw(spds); }

    yarp::dev::ReturnValue setTrajSpeedsRaw(int n_joint, const int * joints, const double * spds) override
    { return impl->setTrajSpeedsRaw(n_joint, joints, spds); }

    yarp::dev::ReturnValue setTrajAccelerationRaw(int j, double acc) override
    { return impl->setTrajAccelerationRaw(j, acc); }

    yarp::dev::ReturnValue setTrajAccelerationsRaw(const double * accs) override
    { return impl->setTrajAccelerationsRaw(accs); }

    yarp::dev::ReturnValue setTrajAccelerationsRaw(int n_joint, const int * joints, const double * accs) override
    { return impl->setTrajAccelerationsRaw(n_joint, joints, accs); }

    yarp::dev::ReturnValue getTrajSpeedRaw(int j, double * spds) override
    { return impl->getTrajSpeedRaw(j, spds); }

    yarp::dev::ReturnValue getTrajSpeedsRaw(double * spds) override
    { return impl->getTrajSpeedsRaw(spds); }

    yarp::dev::ReturnValue getTrajSpeedsRaw(int n_joint, const int * joints, double * spds) override
    { return impl->getTrajSpeedsRaw(n_joint, joints, spds); }

    yarp::dev::ReturnValue getTrajAccelerationRaw(int j, double * acc) override
    { return impl->getTrajAccelerationRaw(j, acc); }

    yarp::dev::ReturnValue getTrajAccelerationsRaw(double * accs) override
    { return impl->getTrajAccelerationsRaw(accs); }

    yarp::dev::ReturnValue getTrajAccelerationsRaw(int n_joint, const int * joints, double * accs) override
    { return impl->getTrajAccelerationsRaw(n_joint, joints, accs); }

    yarp::dev::ReturnValue stopRaw(int j) override
    { return impl->stopRaw(j); }

    yarp::dev::ReturnValue stopRaw() override
    { return impl->stopRaw(); }

    yarp::dev::ReturnValue stopRaw(int n_joint, const int * joints) override
    { return impl->stopRaw(n_joint, joints); }

    yarp::dev::ReturnValue getTargetPositionRaw(int joint, double * ref) override
    { return impl->getTargetPositionRaw(joint, ref); }

    yarp::dev::ReturnValue getTargetPositionsRaw(double * refs) override
    { return impl->getTargetPositionsRaw(refs); }

    yarp::dev::ReturnValue getTargetPositionsRaw(int n_joint, const int * joints, double * refs) override
    { return impl->getTargetPositionsRaw(n_joint, joints, refs); }

    // ------- IPositionDirectRaw declarations. Implementation in IPositionDirectRawImpl.cpp -------

    yarp::dev::ReturnValue setPositionRaw(int j, double ref) override
    { return impl->setPositionRaw(j, ref); }

    yarp::dev::ReturnValue setPositionsRaw(const double * refs) override
    { return impl->setPositionsRaw(refs); }

    yarp::dev::ReturnValue setPositionsRaw(int n_joint, const int * joints, const double * refs) override
    { return impl->setPositionsRaw(n_joint, joints, refs); }

    yarp::dev::ReturnValue getRefPositionRaw(int joint, double * ref) override
    { return impl->getRefPositionRaw(joint, ref); }

    yarp::dev::ReturnValue getRefPositionsRaw(double * refs) override
    { return impl->getRefPositionsRaw(refs); }

    yarp::dev::ReturnValue getRefPositionsRaw(int n_joint, const int * joints, double * refs) override
    { return impl->getRefPositionsRaw(n_joint, joints, refs); }

    // ------- IRemoteVariablesRaw declarations. Implementation in IRemoteVariablesRawImpl.cpp -------

    yarp::dev::ReturnValue getRemoteVariableRaw(std::string key, yarp::os::Bottle & val) override
    { return impl->getRemoteVariableRaw(key, val); }

    yarp::dev::ReturnValue setRemoteVariableRaw(std::string key, const yarp::os::Bottle & val) override
    { return impl->setRemoteVariableRaw(key, val); }

    yarp::dev::ReturnValue getRemoteVariablesListRaw(yarp::os::Bottle * listOfKeys) override
    { return impl->getRemoteVariablesListRaw(listOfKeys); }

    // -------- ITorqueControlRaw declarations. Implementation in ITorqueControlRawImpl.cpp --------

    yarp::dev::ReturnValue getRefTorqueRaw(int j, double * t) override
    { return impl->getRefTorqueRaw(j, t); }

    yarp::dev::ReturnValue getRefTorquesRaw(double * t) override
    { return impl->getRefTorquesRaw(t); }

    yarp::dev::ReturnValue setRefTorqueRaw(int j, double t) override
    { return impl->setRefTorqueRaw(j, t); }

    yarp::dev::ReturnValue setRefTorquesRaw(int n_joint, const int * joints, const double * t) override
    { return impl->setRefTorquesRaw(n_joint, joints, t); }

    yarp::dev::ReturnValue setRefTorquesRaw(const double * t) override
    { return impl->setRefTorquesRaw(t); }

    yarp::dev::ReturnValue getTorqueRaw(int j, double * t) override
    { return impl->getTorqueRaw(j, t); }

    yarp::dev::ReturnValue getTorquesRaw(double * t) override
    { return impl->getTorquesRaw(t); }

    yarp::dev::ReturnValue getTorqueRangeRaw(int j, double * min, double * max) override
    { return impl->getTorqueRangeRaw(j, min, max); }

    yarp::dev::ReturnValue getTorqueRangesRaw(double * min, double * max) override
    { return impl->getTorqueRangesRaw(min, max); }

    yarp::dev::ReturnValue getMotorTorqueParamsRaw(int j, yarp::dev::MotorTorqueParameters * params) override
    { return impl->getMotorTorqueParamsRaw(j, params); }

    yarp::dev::ReturnValue setMotorTorqueParamsRaw(int j, const yarp::dev::MotorTorqueParameters params) override
    { return impl->setMotorTorqueParamsRaw(j, params); }

    //  --------- IVelocityControlRaw declarations. Implementation in IVelocityControlRawImpl.cpp ---------

    yarp::dev::ReturnValue velocityMoveRaw(int j, double sp) override
    { return impl->velocityMoveRaw(j, sp); }

    yarp::dev::ReturnValue velocityMoveRaw(const double * sp) override
    { return impl->velocityMoveRaw(sp); }

    yarp::dev::ReturnValue velocityMoveRaw(int n_joint, const int * joints, const double * spds) override
    { return impl->velocityMoveRaw(n_joint, joints, spds); }

    yarp::dev::ReturnValue getTargetVelocityRaw(int joint, double * vel) override
    { return impl->getTargetVelocityRaw(joint, vel); }

    yarp::dev::ReturnValue getTargetVelocitiesRaw(double * vels) override
    { return impl->getTargetVelocitiesRaw(vels); }

    yarp::dev::ReturnValue getTargetVelocitiesRaw(int n_joint, const int * joints, double * vels) override
    { return impl->getTargetVelocitiesRaw(n_joint, joints, vels); }

private:

    roboticslab::TechnosoftIposBase * impl {nullptr};
};

#endif // __TECHNOSOFT_IPOS_HPP__
