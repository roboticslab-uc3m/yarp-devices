// -*- mode:C++; tab-width:4; c-basic-offset:4; indent-tabs-mode:nil -*-

#ifndef __CAN_BUS_BROKER_HPP__
#define __CAN_BUS_BROKER_HPP__

#include <vector>

#include <yarp/conf/version.h>

#include <yarp/dev/ControlBoardInterfaces.h>
#include <yarp/dev/MultipleAnalogSensorsInterfaces.h>

#include "DeviceMapper.hpp"
#include "SingleBusBroker.hpp"
#include "SyncPeriodicThread.hpp"
#include "CanBusBroker_ParamsParser.h"

#define CHECK_JOINT(j) do { int n = deviceMapper.getControlledAxes(); if ((j) < 0 || (j) > n - 1) return yarp::dev::ReturnValue_error_input_out_of_bounds; } while (0)

/**
 * @ingroup YarpPlugins
 * @defgroup CanBusBroker
 * @brief Contains CanBusBroker.
 */

/**
 * @ingroup CanBusBroker
 * @brief CAN-oriented control board that implements all YARP motor interfaces.
 *
 * This control board wrapper subdevice exposes motor commands to CAN nodes
 * modelled as wrapped motor raw subdevices (i.e. devices which implement the
 * xxxRaw interface counterparts). At the core of this driver class, another set
 * of wrapped devices implements hardware connection to a physical CAN bus, thus
 * allowing CAN reads and writes that CanBusBroker manages asynchronously with
 * regard to exposed YARP commands (see @ref CanReaderWriterThread).
 *
 * This device also supports fake CAN buses and fake CAN nodes, see
 * <a href="https://github.com/roboticslab-uc3m/yarp-devices/issues/241#issuecomment-569112698">instructions</a>.
 */
class CanBusBroker : public yarp::dev::DeviceDriver,
                     public CanBusBroker_ParamsParser,
                     // control board interfaces
                     public yarp::dev::IAmplifierControl,
                     public yarp::dev::IAxisInfo,
                     public yarp::dev::IControlCalibration,
                     public yarp::dev::IControlLimits,
                     public yarp::dev::IControlMode,
                     public yarp::dev::ICurrentControl,
                     public yarp::dev::IEncodersTimed,
                     public yarp::dev::IImpedanceControl,
                     public yarp::dev::IInteractionMode,
                     public yarp::dev::IJointBrake,
                     public yarp::dev::IJointFault,
                     public yarp::dev::IMotor,
                     public yarp::dev::IMotorEncoders,
                     public yarp::dev::IPidControl,
                     public yarp::dev::IPositionControl,
                     public yarp::dev::IPositionDirect,
                     public yarp::dev::IPWMControl,
                     public yarp::dev::IRemoteVariables,
                     public yarp::dev::ITorqueControl,
                     public yarp::dev::IVelocityControl,
                     public yarp::dev::IVelocityDirect,
                     // multiple analog sensors interfaces
                     public yarp::dev::IContactLoadCellArrays,
                     public yarp::dev::IEncoderArrays,
                     public yarp::dev::ILinearVelocitySensors,
                     public yarp::dev::IOrientationSensors,
                     public yarp::dev::IPositionSensors,
                     public yarp::dev::ISixAxisForceTorqueSensors,
                     public yarp::dev::ISkinPatches,
                     public yarp::dev::ITemperatureSensors,
                     public yarp::dev::IThreeAxisAngularAccelerometers,
                     public yarp::dev::IThreeAxisGyroscopes,
                     public yarp::dev::IThreeAxisLinearAccelerometers,
                     public yarp::dev::IThreeAxisMagnetometers
{
public:

    // -------- DeviceDriver declarations. Implementation in DeviceDriverImpl.cpp --------

    bool open(yarp::os::Searchable & config) override;
    bool close() override;

    // ---------- CONTROL BOARD INTERFACES ----------

    // --------- IAmplifierControl declarations. Implementation in IAmplifierControlImpl.cpp ---------

    yarp::dev::ReturnValue enableAmp(int j) override;
    yarp::dev::ReturnValue disableAmp(int j) override;
    yarp::dev::ReturnValue getAmpStatus(int j, int * v) override;
    yarp::dev::ReturnValue getAmpStatus(int * st) override;
    //yarp::dev::ReturnValue getCurrent(int j, double * val) override;
    //yarp::dev::ReturnValue getCurrents(double * vals) override;
    yarp::dev::ReturnValue getMaxCurrent(int j, double * v) override;
    yarp::dev::ReturnValue setMaxCurrent(int j, double v) override;
    yarp::dev::ReturnValue getNominalCurrent(int m, double * val) override;
    yarp::dev::ReturnValue setNominalCurrent(int m, double val) override;
    yarp::dev::ReturnValue getPeakCurrent(int m, double * val) override;
    yarp::dev::ReturnValue setPeakCurrent(int m, double val) override;
    yarp::dev::ReturnValue getPWM(int j, double * val) override;
    yarp::dev::ReturnValue getPWMLimit(int j, double * val) override;
    yarp::dev::ReturnValue setPWMLimit(int j, double val) override;
    yarp::dev::ReturnValue getPowerSupplyVoltage(int j, double * val) override;

    // --------- IAxisInfo declarations. Implementation in IAxisInfoImpl.cpp ---------

    yarp::dev::ReturnValue getAxisName(int axis, std::string & name) override;
    yarp::dev::ReturnValue getJointType(int axis, yarp::dev::JointTypeEnum & type) override;

    // --------- IControlCalibration declarations. Implementation in IControlCalibrationImpl.cpp ---------

    yarp::dev::ReturnValue calibrateAxisWithParams(int axis, unsigned int type, double p1, double p2, double p3) override;
    yarp::dev::ReturnValue setCalibrationParameters(int axis, const yarp::dev::CalibrationParameters & params) override;
    yarp::dev::ReturnValue calibrationDone(int j) override;

    // --------- IControlLimits declarations. Implementation in IControlLimitsImpl.cpp ---------

    yarp::dev::ReturnValue setPosLimits(int axis, double min, double max) override;
    yarp::dev::ReturnValue getPosLimits(int axis, double * min, double * max) override;
    yarp::dev::ReturnValue setVelLimits(int axis, double min, double max) override;
    yarp::dev::ReturnValue getVelLimits(int axis, double * min, double * max) override;

    // --------- IControlMode declarations. Implementation in IControlModeImpl.cpp ---------

    yarp::dev::ReturnValue getAvailableControlModes(int j, std::vector<yarp::dev::SelectableControlModeEnum> & avail) override;
    yarp::dev::ReturnValue getControlMode(int j, yarp::dev::ControlModeEnum & mode) override;
    yarp::dev::ReturnValue getControlModes(std::vector<yarp::dev::ControlModeEnum> & modes) override;
    yarp::dev::ReturnValue getControlModes(const std::vector<int> & joints, std::vector<yarp::dev::ControlModeEnum> & modes) override;
    yarp::dev::ReturnValue setControlMode(int j, yarp::dev::SelectableControlModeEnum mode) override;
    yarp::dev::ReturnValue setControlModes(const std::vector<int> & joints, const std::vector<yarp::dev::SelectableControlModeEnum> & modes) override;
    yarp::dev::ReturnValue setControlModes(const std::vector<yarp::dev::SelectableControlModeEnum> & modes) override;

    // --------- ICurrentControl declarations. Implementation in ICurrentControlImpl.cpp ---------

    //yarp::dev::ReturnValue getNumberOfMotors(int * ax) override;
    yarp::dev::ReturnValue getCurrent(int m, double * curr) override;
    yarp::dev::ReturnValue getCurrents(double * currs) override;
    yarp::dev::ReturnValue getCurrentRange(int m, double * min, double * max) override;
    yarp::dev::ReturnValue getCurrentRanges(double * mins, double * maxs) override;
    yarp::dev::ReturnValue setRefCurrent(int m, double curr) override;
    yarp::dev::ReturnValue setRefCurrents(const double * currs) override;
    yarp::dev::ReturnValue setRefCurrents(int n_motor, const int * motors, const double * currs) override;
    yarp::dev::ReturnValue getRefCurrent(int m, double * curr) override;
    yarp::dev::ReturnValue getRefCurrents(double * currs) override;

    // ---------- IEncoders declarations. Implementation in IEncodersImpl.cpp ----------

    yarp::dev::ReturnValue getAxes(std::size_t & ax) override;
    yarp::dev::ReturnValue resetEncoder(int j) override;
    yarp::dev::ReturnValue resetEncoders() override;
    yarp::dev::ReturnValue setEncoder(int j, double val) override;
    yarp::dev::ReturnValue setEncoders(const double * vals) override;
    yarp::dev::ReturnValue getEncoder(int j, double * v) override;
    yarp::dev::ReturnValue getEncoders(double * encs) override;
    yarp::dev::ReturnValue getEncoderSpeed(int j, double * spd) override;
    yarp::dev::ReturnValue getEncoderSpeeds(double * spds) override;
    yarp::dev::ReturnValue getEncoderAcceleration(int j, double * spds) override;
    yarp::dev::ReturnValue getEncoderAccelerations(double * accs) override;

    // ---------- IEncodersTimed declarations. Implementation in IEncodersImpl.cpp ----------

    yarp::dev::ReturnValue getEncoderTimed(int j, double * encs, double * time) override;
    yarp::dev::ReturnValue getEncodersTimed(double * encs, double * times) override;

    // --------- IImpedanceControl declarations. Implementation in IImpedanceControlImpl.cpp ---------

    //yarp::dev::ReturnValue getAxes(int * ax) override;
    yarp::dev::ReturnValue getImpedance(int j, double * stiffness, double * damping) override;
    yarp::dev::ReturnValue setImpedance(int j, double stiffness, double damping) override;
    yarp::dev::ReturnValue setImpedanceOffset(int j, double offset) override;
    yarp::dev::ReturnValue getImpedanceOffset(int j, double * offset) override;
    yarp::dev::ReturnValue getCurrentImpedanceLimit(int j, double * min_stiff, double * max_stiff, double * min_damp, double * max_damp) override;

    // -----------IInteractionMode declarations. Implementation in IInteractionModeImpl.cpp --------------

    yarp::dev::ReturnValue getInteractionMode(int axis, yarp::dev::InteractionModeEnum & mode) override;
    yarp::dev::ReturnValue getInteractionModes(std::vector<yarp::dev::InteractionModeEnum> & modes) override;
    yarp::dev::ReturnValue getInteractionModes(const std::vector<int> & joints, std::vector<yarp::dev::InteractionModeEnum> & modes) override;
    yarp::dev::ReturnValue setInteractionMode(int axis, yarp::dev::InteractionModeEnum mode) override;
    yarp::dev::ReturnValue setInteractionModes(const std::vector<yarp::dev::InteractionModeEnum> & modes) override;
    yarp::dev::ReturnValue setInteractionModes(const std::vector<int> & joints, const std::vector<yarp::dev::InteractionModeEnum> & modes) override;

    // --------- IJointBrake declarations. Implementation in IJointBrakeImpl.cpp ---------

    yarp::dev::ReturnValue isJointBraked(int j, bool & braked) const override;
    yarp::dev::ReturnValue setManualBrakeActive(int j, bool active) override;
    yarp::dev::ReturnValue setAutoBrakeEnabled(int j, bool enabled) override;
    yarp::dev::ReturnValue getAutoBrakeEnabled(int j, bool & enabled) const override;

    // --------- IJointFault declarations. Implementation in IJointFaultImpl.cpp ---------

    yarp::dev::ReturnValue getLastJointFault(int j, int & fault, std::string & message) override;

    // --------- IMotor declarations. Implementation in IMotorImpl.cpp ---------

    yarp::dev::ReturnValue getNumberOfMotors(int * num) override;
    yarp::dev::ReturnValue getTemperature(int m, double * val) override;
    yarp::dev::ReturnValue getTemperatures(double * vals) override;
    yarp::dev::ReturnValue getTemperatureLimit(int m, double * temp) override;
    yarp::dev::ReturnValue setTemperatureLimit(int m, double temp) override;
    yarp::dev::ReturnValue getGearboxRatio(int m, double * val) override;
    yarp::dev::ReturnValue setGearboxRatio(int m, double val) override;

    // --------- IMotorEncoders declarations. Implementation in IMotorEncodersImpl.cpp ---------

    yarp::dev::ReturnValue getNumberOfMotorEncoders(int * num) override;
    yarp::dev::ReturnValue resetMotorEncoder(int m) override;
    yarp::dev::ReturnValue resetMotorEncoders() override;
    yarp::dev::ReturnValue setMotorEncoderCountsPerRevolution(int m, double cpr) override;
    yarp::dev::ReturnValue getMotorEncoderCountsPerRevolution(int m, double * cpr) override;
    yarp::dev::ReturnValue setMotorEncoder(int m, double val) override;
    yarp::dev::ReturnValue setMotorEncoders(const double * vals) override;
    yarp::dev::ReturnValue getMotorEncoder(int m, double * v) override;
    yarp::dev::ReturnValue getMotorEncoders(double * encs) override;
    yarp::dev::ReturnValue getMotorEncoderTimed(int m, double * enc, double * stamp) override;
    yarp::dev::ReturnValue getMotorEncodersTimed(double * encs, double * stamps) override;
    yarp::dev::ReturnValue getMotorEncoderSpeed(int m, double * sp) override;
    yarp::dev::ReturnValue getMotorEncoderSpeeds(double *spds) override;
    yarp::dev::ReturnValue getMotorEncoderAcceleration(int m, double * acc) override;
    yarp::dev::ReturnValue getMotorEncoderAccelerations(double * accs) override;

    // --------- IPidControl declarations. Implementation in IPidControlImpl.cpp ---------

    yarp::dev::ReturnValue getAvailablePids(int j, std::vector<yarp::dev::PidControlTypeEnum> & avail) override;
    yarp::dev::ReturnValue setPid(const yarp::dev::PidControlTypeEnum & pidtype, int j, const yarp::dev::Pid & pid) override;
    yarp::dev::ReturnValue setPids(const yarp::dev::PidControlTypeEnum & pidtype, const yarp::dev::Pid * pids) override;
    yarp::dev::ReturnValue setPidReference(const yarp::dev::PidControlTypeEnum & pidtype, int j, double ref) override;
    yarp::dev::ReturnValue setPidReferences(const yarp::dev::PidControlTypeEnum & pidtype, const double * refs) override;
    yarp::dev::ReturnValue setPidErrorLimit(const yarp::dev::PidControlTypeEnum & pidtype, int j, double limit) override;
    yarp::dev::ReturnValue setPidErrorLimits(const yarp::dev::PidControlTypeEnum & pidtype, const double * limits) override;
    yarp::dev::ReturnValue getPidError(const yarp::dev::PidControlTypeEnum & pidtype, int j, double * err) override;
    yarp::dev::ReturnValue getPidErrors(const yarp::dev::PidControlTypeEnum & pidtype, double * errs) override;
    yarp::dev::ReturnValue getPidOutput(const yarp::dev::PidControlTypeEnum & pidtype, int j, double * out) override;
    yarp::dev::ReturnValue getPidOutputs(const yarp::dev::PidControlTypeEnum & pidtype, double * outs) override;
    yarp::dev::ReturnValue getPid(const yarp::dev::PidControlTypeEnum & pidtype, int j, yarp::dev::Pid * pid) override;
    yarp::dev::ReturnValue getPids(const yarp::dev::PidControlTypeEnum & pidtype, yarp::dev::Pid * pids) override;
    yarp::dev::ReturnValue getPidOffset(const yarp::dev::PidControlTypeEnum & pidtype, int j, double & v) override;
    yarp::dev::ReturnValue getPidFeedforward(const yarp::dev::PidControlTypeEnum & pidtype, int j, double & v) override;
    yarp::dev::ReturnValue getPidExtraInfo(const yarp::dev::PidControlTypeEnum & pidtype, int j, yarp::dev::PidExtraInfo & info) override;
    yarp::dev::ReturnValue getPidExtraInfos(const yarp::dev::PidControlTypeEnum & pidtype, std::vector<yarp::dev::PidExtraInfo> & info) override;
    yarp::dev::ReturnValue getPidReference(const yarp::dev::PidControlTypeEnum & pidtype, int j, double * ref) override;
    yarp::dev::ReturnValue getPidReferences(const yarp::dev::PidControlTypeEnum & pidtype, double * refs) override;
    yarp::dev::ReturnValue getPidErrorLimit(const yarp::dev::PidControlTypeEnum & pidtype, int j, double * limit) override;
    yarp::dev::ReturnValue getPidErrorLimits(const yarp::dev::PidControlTypeEnum & pidtype, double * limits) override;
    yarp::dev::ReturnValue resetPid(const yarp::dev::PidControlTypeEnum & pidtype, int j) override;
    yarp::dev::ReturnValue disablePid(const yarp::dev::PidControlTypeEnum & pidtype, int j) override;
    yarp::dev::ReturnValue enablePid(const yarp::dev::PidControlTypeEnum & pidtype, int j) override;
    yarp::dev::ReturnValue setPidOffset(const yarp::dev::PidControlTypeEnum & pidtype, int j, double v) override;
    yarp::dev::ReturnValue setPidFeedforward(const yarp::dev::PidControlTypeEnum & pidtype, int j, double v) override;
    yarp::dev::ReturnValue isPidEnabled(const yarp::dev::PidControlTypeEnum & pidtype, int j, bool & enabled) override;

    // ------- IPositionControl declarations. Implementation in IPositionControlImpl.cpp -------

    //yarp::dev::ReturnValue getAxes(std::size_t & ax) override;
    yarp::dev::ReturnValue positionMove(int j, double ref) override;
    yarp::dev::ReturnValue positionMove(const double * refs) override;
    yarp::dev::ReturnValue positionMove(int n_joint, const int * joints, const double * refs) override;
    yarp::dev::ReturnValue relativeMove(int j, double delta) override;
    yarp::dev::ReturnValue relativeMove(const double * deltas) override;
    yarp::dev::ReturnValue relativeMove(int n_joint, const int * joints, const double * deltas) override;
    yarp::dev::ReturnValue checkMotionDone(int j, bool & flag) override;
    yarp::dev::ReturnValue checkMotionDone(bool & flag) override;
    yarp::dev::ReturnValue checkMotionDone(const std::vector<int> & joints, bool & flag) override;
    yarp::dev::ReturnValue setTrajSpeed(int j, double sp) override;
    yarp::dev::ReturnValue setTrajSpeeds(const double * spds) override;
    yarp::dev::ReturnValue setTrajSpeeds(int n_joint, const int * joints, const double * spds) override;
    yarp::dev::ReturnValue getTrajSpeed(int j, double * ref) override;
    yarp::dev::ReturnValue getTrajSpeeds(double * spds) override;
    yarp::dev::ReturnValue getTrajSpeeds(int n_joint, const int * joints, double * spds) override;
    yarp::dev::ReturnValue setTrajAcceleration(int j, double acc) override;
    yarp::dev::ReturnValue setTrajAccelerations(const double * accs) override;
    yarp::dev::ReturnValue setTrajAccelerations(int n_joint, const int * joints, const double * accs) override;
    yarp::dev::ReturnValue getTrajAcceleration(int j, double * acc) override;
    yarp::dev::ReturnValue getTrajAccelerations(double * accs) override;
    yarp::dev::ReturnValue getTrajAccelerations(int n_joint, const int * joints, double * accs) override;
    yarp::dev::ReturnValue stop(int j) override;
    yarp::dev::ReturnValue stop() override;
    yarp::dev::ReturnValue stop(int n_joint, const int *joints) override;
    yarp::dev::ReturnValue getTargetPosition(int joint, double * ref) override;
    yarp::dev::ReturnValue getTargetPositions(double * refs) override;
    yarp::dev::ReturnValue getTargetPositions(int n_joint, const int * joints, double * refs) override;

    // ------- IPositionDirect declarations. Implementation in IPositionDirectImpl.cpp -------

    //yarp::dev::ReturnValue getAxes(std::size_t & ax) override;
    yarp::dev::ReturnValue setPosition(int j, double ref) override;
    yarp::dev::ReturnValue setPositions(const double * refs) override;
    yarp::dev::ReturnValue setPositions(int n_joint, const int * joints, const double * refs) override;
    yarp::dev::ReturnValue getRefPosition(int joint, double * ref) override;
    yarp::dev::ReturnValue getRefPositions(double * refs) override;
    yarp::dev::ReturnValue getRefPositions(int n_joint, const int * joints, double * refs) override;

    // --------- IPWMControl declarations. Implementation in IPWMControlImpl.cpp ---------

    //yarp::dev::ReturnValue getNumberOfMotors(int * number) override;
    yarp::dev::ReturnValue setRefDutyCycle(int m, double ref) override;
    yarp::dev::ReturnValue setRefDutyCycles(const double * refs) override;
    yarp::dev::ReturnValue getRefDutyCycle(int m, double * ref) override;
    yarp::dev::ReturnValue getRefDutyCycles(double * refs) override;
    yarp::dev::ReturnValue getDutyCycle(int m, double * val) override;
    yarp::dev::ReturnValue getDutyCycles(double * vals) override;

    // ----------- IRemoteVariables declarations. Implementation in IRemoteVariablesImpl.cpp --------------

    yarp::dev::ReturnValue getRemoteVariable(std::string key, yarp::os::Bottle & val) override;
    yarp::dev::ReturnValue setRemoteVariable(std::string key, const yarp::os::Bottle & val) override;
    yarp::dev::ReturnValue getRemoteVariablesList(yarp::os::Bottle * listOfKeys) override;

    // -------- ITorqueControl declarations. Implementation in ITorqueControlImpl.cpp --------

    //yarp::dev::ReturnValue getAxes(std::size_t & ax) override;
    yarp::dev::ReturnValue getRefTorque(int j, double * t) override;
    yarp::dev::ReturnValue getRefTorques(double * t) override;
    yarp::dev::ReturnValue setRefTorque(int j, double t) override;
    yarp::dev::ReturnValue setRefTorques(const double * t) override;
    yarp::dev::ReturnValue setRefTorques(int n_joint, const int * joints, const double * t) override;
    yarp::dev::ReturnValue getMotorTorqueParams(int j, yarp::dev::MotorTorqueParameters * params) override;
    yarp::dev::ReturnValue setMotorTorqueParams(int j, const yarp::dev::MotorTorqueParameters params) override;
    yarp::dev::ReturnValue getTorque(int j, double * t) override;
    yarp::dev::ReturnValue getTorques(double * t) override;
    yarp::dev::ReturnValue getTorqueRange(int j, double * min, double * max) override;
    yarp::dev::ReturnValue getTorqueRanges(double * min, double * max) override;

    // --------- IVelocityControl declarations. Implementation in IVelocityControlImpl.cpp ---------

    //yarp::dev::ReturnValue getAxes(std::size_t & ax) override;
    yarp::dev::ReturnValue velocityMove(int j, double spd) override;
    yarp::dev::ReturnValue velocityMove(const double * spds) override;
    yarp::dev::ReturnValue velocityMove(int n_joint, const int * joints, const double * spds) override;
    yarp::dev::ReturnValue getTargetVelocity(int joint, double * vel) override;
    yarp::dev::ReturnValue getTargetVelocities(double * vels) override;
    yarp::dev::ReturnValue getTargetVelocities(int n_joint, const int * joints, double * vels) override;

    // ---------- IVelocityDirect declarations. Implementation in IVelocityDirectImpl.cpp ---------

    yarp::dev::ReturnValue setRefVelocity(int jnt, double vel) override;
    yarp::dev::ReturnValue setRefVelocity(const std::vector<double> & vels) override;
    yarp::dev::ReturnValue setRefVelocity(const std::vector<int> & jnts, const std::vector<double> & vels) override;
    yarp::dev::ReturnValue getRefVelocity(int jnt, double & vel) override;
    yarp::dev::ReturnValue getRefVelocity(std::vector<double> & vels) override;
    yarp::dev::ReturnValue getRefVelocity(const std::vector<int> & jnts, std::vector<double> & vels) override;

    // ---------- MULTIPLE ANALOG SENSORS INTERFACES ----------

    // --------- IContactLoadCellArrays declarations. Implementation in IContactLoadCellArraysImpl.cpp ---------

#if YARP_VERSION_COMPARE(>=, 4, 1, 0)
    yarp::dev::ReturnValue getNrOfContactLoadCellArrays(std::size_t & num) const override;
    yarp::dev::MAS_status getContactLoadCellArrayStatus(std::size_t sens_index) const override;
    yarp::dev::ReturnValue getContactLoadCellArrayName(std::size_t sens_index, std::string & name) const override;
    yarp::dev::ReturnValue getContactLoadCellArrayMeasure(std::size_t sens_index, yarp::sig::Vector & out, double & timestamp) const override;
    std::size_t getContactLoadCellArraySize(std::size_t sens_index) const override;
#else
    std::size_t getNrOfContactLoadCellArrays() const override;
    yarp::dev::MAS_status getContactLoadCellArrayStatus(std::size_t sens_index) const override;
    bool getContactLoadCellArrayName(std::size_t sens_index, std::string & name) const override;
    bool getContactLoadCellArrayMeasure(std::size_t sens_index, yarp::sig::Vector & out, double & timestamp) const override;
    std::size_t getContactLoadCellArraySize(std::size_t sens_index) const override;
#endif

    // --------- IEncoderArrays declarations. Implementation in IEncoderArraysImpl.cpp ---------

#if YARP_VERSION_COMPARE(>=, 4, 1, 0)
    yarp::dev::ReturnValue getNrOfEncoderArrays(std::size_t & num) const override;
    yarp::dev::MAS_status getEncoderArrayStatus(std::size_t sens_index) const override;
    yarp::dev::ReturnValue getEncoderArrayName(std::size_t sens_index, std::string & name) const override;
    yarp::dev::ReturnValue getEncoderArrayMeasure(std::size_t sens_index, yarp::sig::Vector & out, double & timestamp) const override;
    std::size_t getEncoderArraySize(std::size_t sens_index) const override;
#else
    std::size_t getNrOfEncoderArrays() const override;
    yarp::dev::MAS_status getEncoderArrayStatus(std::size_t sens_index) const override;
    bool getEncoderArrayName(std::size_t sens_index, std::string & name) const override;
    bool getEncoderArrayMeasure(std::size_t sens_index, yarp::sig::Vector & out, double & timestamp) const override;
    std::size_t getEncoderArraySize(std::size_t sens_index) const override;
#endif

    // --------- ILinearVelocitySensors declarations. Implementation in ILinearVelocitySensorsImpl.cpp ---------

#if YARP_VERSION_COMPARE(>=, 4, 1, 0)
    yarp::dev::ReturnValue getNrOfLinearVelocitySensors(std::size_t & num) const override;
    yarp::dev::MAS_status getLinearVelocitySensorStatus(std::size_t sens_index) const override;
    yarp::dev::ReturnValue getLinearVelocitySensorName(std::size_t sens_index, std::string & name) const override;
    yarp::dev::ReturnValue getLinearVelocitySensorFrameName(std::size_t sens_index, std::string & frameName) const override;
    yarp::dev::ReturnValue getLinearVelocitySensorMeasure(std::size_t sens_index, yarp::sig::Vector & out, double & timestamp) const override;
#else
    std::size_t getNrOfLinearVelocitySensors() const override;
    yarp::dev::MAS_status getLinearVelocitySensorStatus(std::size_t sens_index) const override;
    bool getLinearVelocitySensorName(std::size_t sens_index, std::string & name) const override;
    bool getLinearVelocitySensorFrameName(std::size_t sens_index, std::string & frameName) const override;
    bool getLinearVelocitySensorMeasure(std::size_t sens_index, yarp::sig::Vector & out, double & timestamp) const override;
#endif

    // --------- IOrientationSensors declarations. Implementation in IOrientationSensorsImpl.cpp ---------

#if YARP_VERSION_COMPARE(>=, 4, 1, 0)
    yarp::dev::ReturnValue getNrOfOrientationSensors(std::size_t & num) const override;
    yarp::dev::MAS_status getOrientationSensorStatus(std::size_t sens_index) const override;
    yarp::dev::ReturnValue getOrientationSensorName(std::size_t sens_index, std::string & name) const override;
    yarp::dev::ReturnValue getOrientationSensorFrameName(std::size_t sens_index, std::string & frameName) const override;
    yarp::dev::ReturnValue getOrientationSensorMeasureAsRollPitchYaw(std::size_t sens_index, yarp::sig::Vector & rpy, double & timestamp) const override;
#else
    std::size_t getNrOfOrientationSensors() const override;
    yarp::dev::MAS_status getOrientationSensorStatus(std::size_t sens_index) const override;
    bool getOrientationSensorName(std::size_t sens_index, std::string & name) const override;
    bool getOrientationSensorFrameName(std::size_t sens_index, std::string & frameName) const override;
    bool getOrientationSensorMeasureAsRollPitchYaw(std::size_t sens_index, yarp::sig::Vector & rpy, double & timestamp) const override;
#endif

    // --------- IPositionSensors declarations. Implementation in IPositionSensorsImpl.cpp ---------

#if YARP_VERSION_COMPARE(>=, 4, 1, 0)
    yarp::dev::ReturnValue getNrOfPositionSensors(std::size_t & num) const override;
    yarp::dev::MAS_status getPositionSensorStatus(std::size_t sens_index) const override;
    yarp::dev::ReturnValue getPositionSensorName(std::size_t sens_index, std::string & name) const override;
    yarp::dev::ReturnValue getPositionSensorFrameName(std::size_t sens_index, std::string & frameName) const override;
    yarp::dev::ReturnValue getPositionSensorMeasure(std::size_t sens_index, yarp::sig::Vector & xyz, double & timestamp) const override;
#else
    std::size_t getNrOfPositionSensors() const override;
    yarp::dev::MAS_status getPositionSensorStatus(std::size_t sens_index) const override;
    bool getPositionSensorName(std::size_t sens_index, std::string & name) const override;
    bool getPositionSensorFrameName(std::size_t sens_index, std::string & frameName) const override;
    bool getPositionSensorMeasure(std::size_t sens_index, yarp::sig::Vector & xyz, double & timestamp) const override;
#endif

    // --------- ISixAxisForceTorqueSensors declarations. Implementation in ISixAxisForceTorqueSensorsImpl.cpp ---------

#if YARP_VERSION_COMPARE(>=, 4, 1, 0)
    yarp::dev::ReturnValue getNrOfSixAxisForceTorqueSensors(std::size_t & num) const override;
    yarp::dev::MAS_status getSixAxisForceTorqueSensorStatus(std::size_t sens_index) const override;
    yarp::dev::ReturnValue getSixAxisForceTorqueSensorName(std::size_t sens_index, std::string & name) const override;
    yarp::dev::ReturnValue getSixAxisForceTorqueSensorFrameName(std::size_t sens_index, std::string & frameName) const override;
    yarp::dev::ReturnValue getSixAxisForceTorqueSensorMeasure(std::size_t sens_index, yarp::sig::Vector & out, double & timestamp) const override;
#else
    std::size_t getNrOfSixAxisForceTorqueSensors() const override;
    yarp::dev::MAS_status getSixAxisForceTorqueSensorStatus(std::size_t sens_index) const override;
    bool getSixAxisForceTorqueSensorName(std::size_t sens_index, std::string & name) const override;
    bool getSixAxisForceTorqueSensorFrameName(std::size_t sens_index, std::string & frameName) const override;
    bool getSixAxisForceTorqueSensorMeasure(std::size_t sens_index, yarp::sig::Vector & out, double & timestamp) const override;
#endif

    // --------- ISkinPatches declarations. Implementation in ISkinPatchesImpl.cpp ---------

#if YARP_VERSION_COMPARE(>=, 4, 1, 0)
    yarp::dev::ReturnValue getNrOfSkinPatches(std::size_t & num) const override;
    yarp::dev::MAS_status getSkinPatchStatus(std::size_t sens_index) const override;
    yarp::dev::ReturnValue getSkinPatchName(std::size_t sens_index, std::string & name) const override;
    yarp::dev::ReturnValue getSkinPatchMeasure(std::size_t sens_index, yarp::sig::Vector & out, double & timestamp) const override;
    std::size_t getSkinPatchSize(std::size_t sens_index) const override;
#else
    std::size_t getNrOfSkinPatches() const override;
    yarp::dev::MAS_status getSkinPatchStatus(std::size_t sens_index) const override;
    bool getSkinPatchName(std::size_t sens_index, std::string & name) const override;
    bool getSkinPatchMeasure(std::size_t sens_index, yarp::sig::Vector & out, double & timestamp) const override;
    std::size_t getSkinPatchSize(std::size_t sens_index) const override;
#endif

    // --------- ITemperatureSensors declarations. Implementation in ITemperatureSensorsImpl.cpp ---------

#if YARP_VERSION_COMPARE(>=, 4, 1, 0)
    yarp::dev::ReturnValue getNrOfTemperatureSensors(std::size_t & num) const override;
    yarp::dev::MAS_status getTemperatureSensorStatus(std::size_t sens_index) const override;
    yarp::dev::ReturnValue getTemperatureSensorName(std::size_t sens_index, std::string & name) const override;
    yarp::dev::ReturnValue getTemperatureSensorFrameName(std::size_t sens_index, std::string & frameName) const override;
    yarp::dev::ReturnValue getTemperatureSensorMeasure(std::size_t sens_index, double & out, double & timestamp) const override;
    yarp::dev::ReturnValue getTemperatureSensorMeasure(std::size_t sens_index, yarp::sig::Vector & out, double & timestamp) const override;
#else
    std::size_t getNrOfTemperatureSensors() const override;
    yarp::dev::MAS_status getTemperatureSensorStatus(std::size_t sens_index) const override;
    bool getTemperatureSensorName(std::size_t sens_index, std::string & name) const override;
    bool getTemperatureSensorFrameName(std::size_t sens_index, std::string & frameName) const override;
    bool getTemperatureSensorMeasure(std::size_t sens_index, double & out, double & timestamp) const override;
    bool getTemperatureSensorMeasure(std::size_t sens_index, yarp::sig::Vector & out, double & timestamp) const override;
#endif

    // --------- IThreeAxisAngularAccelerometers declarations. Implementation in IThreeAxisAngularAccelerometersImpl.cpp ---------

#if YARP_VERSION_COMPARE(>=, 4, 1, 0)
    yarp::dev::ReturnValue getNrOfThreeAxisAngularAccelerometers(std::size_t & num) const override;
    yarp::dev::MAS_status getThreeAxisAngularAccelerometerStatus(std::size_t sens_index) const override;
    yarp::dev::ReturnValue getThreeAxisAngularAccelerometerName(std::size_t sens_index, std::string & name) const override;
    yarp::dev::ReturnValue getThreeAxisAngularAccelerometerFrameName(std::size_t sens_index, std::string & frameName) const override;
    yarp::dev::ReturnValue getThreeAxisAngularAccelerometerMeasure(std::size_t sens_index, yarp::sig::Vector & out, double & timestamp) const override;
#else
    std::size_t getNrOfThreeAxisAngularAccelerometers() const override;
    yarp::dev::MAS_status getThreeAxisAngularAccelerometerStatus(std::size_t sens_index) const override;
    bool getThreeAxisAngularAccelerometerName(std::size_t sens_index, std::string & name) const override;
    bool getThreeAxisAngularAccelerometerFrameName(std::size_t sens_index, std::string & frameName) const override;
    bool getThreeAxisAngularAccelerometerMeasure(std::size_t sens_index, yarp::sig::Vector & out, double & timestamp) const override;
#endif

    // --------- IThreeAxisGyroscopes declarations. Implementation in IThreeAxisGyroscopesImpl.cpp ---------

#if YARP_VERSION_COMPARE(>=, 4, 1, 0)
    yarp::dev::ReturnValue getNrOfThreeAxisGyroscopes(std::size_t & num) const override;
    yarp::dev::MAS_status getThreeAxisGyroscopeStatus(std::size_t sens_index) const override;
    yarp::dev::ReturnValue getThreeAxisGyroscopeName(std::size_t sens_index, std::string & name) const override;
    yarp::dev::ReturnValue getThreeAxisGyroscopeFrameName(std::size_t sens_index, std::string & frameName) const override;
    yarp::dev::ReturnValue getThreeAxisGyroscopeMeasure(std::size_t sens_index, yarp::sig::Vector & out, double & timestamp) const override;
#else
    std::size_t getNrOfThreeAxisGyroscopes() const override;
    yarp::dev::MAS_status getThreeAxisGyroscopeStatus(std::size_t sens_index) const override;
    bool getThreeAxisGyroscopeName(std::size_t sens_index, std::string & name) const override;
    bool getThreeAxisGyroscopeFrameName(std::size_t sens_index, std::string & frameName) const override;
    bool getThreeAxisGyroscopeMeasure(std::size_t sens_index, yarp::sig::Vector & out, double & timestamp) const override;
#endif

    // --------- IThreeAxisLinearAccelerometers declarations. Implementation in IThreeAxisLinearAccelerometersImpl.cpp ---------

#if YARP_VERSION_COMPARE(>=, 4, 1, 0)
    yarp::dev::ReturnValue getNrOfThreeAxisLinearAccelerometers(std::size_t & num) const override;
    yarp::dev::MAS_status getThreeAxisLinearAccelerometerStatus(std::size_t sens_index) const override;
    yarp::dev::ReturnValue getThreeAxisLinearAccelerometerName(std::size_t sens_index, std::string & name) const override;
    yarp::dev::ReturnValue getThreeAxisLinearAccelerometerFrameName(std::size_t sens_index, std::string & frameName) const override;
    yarp::dev::ReturnValue getThreeAxisLinearAccelerometerMeasure(std::size_t sens_index, yarp::sig::Vector & out, double & timestamp) const override;
#else
    std::size_t getNrOfThreeAxisLinearAccelerometers() const override;
    yarp::dev::MAS_status getThreeAxisLinearAccelerometerStatus(std::size_t sens_index) const override;
    bool getThreeAxisLinearAccelerometerName(std::size_t sens_index, std::string & name) const override;
    bool getThreeAxisLinearAccelerometerFrameName(std::size_t sens_index, std::string & frameName) const override;
    bool getThreeAxisLinearAccelerometerMeasure(std::size_t sens_index, yarp::sig::Vector & out, double & timestamp) const override;
#endif

    // --------- IThreeAxisMagnetometers declarations. Implementation in IThreeAxisMagnetometersImpl.cpp ---------

#if YARP_VERSION_COMPARE(>=, 4, 1, 0)
    yarp::dev::ReturnValue getNrOfThreeAxisMagnetometers(std::size_t & num) const override;
    yarp::dev::MAS_status getThreeAxisMagnetometerStatus(std::size_t sens_index) const override;
    yarp::dev::ReturnValue getThreeAxisMagnetometerName(std::size_t sens_index, std::string & name) const override;
    yarp::dev::ReturnValue getThreeAxisMagnetometerFrameName(std::size_t sens_index, std::string & frameName) const override;
    yarp::dev::ReturnValue getThreeAxisMagnetometerMeasure(std::size_t sens_index, yarp::sig::Vector & out, double & timestamp) const override;
#else
    std::size_t getNrOfThreeAxisMagnetometers() const override;
    yarp::dev::MAS_status getThreeAxisMagnetometerStatus(std::size_t sens_index) const override;
    bool getThreeAxisMagnetometerName(std::size_t sens_index, std::string & name) const override;
    bool getThreeAxisMagnetometerFrameName(std::size_t sens_index, std::string & frameName) const override;
    bool getThreeAxisMagnetometerMeasure(std::size_t sens_index, yarp::sig::Vector & out, double & timestamp) const override;
#endif

private:
    roboticslab::DeviceMapper deviceMapper;

    std::vector<yarp::dev::PolyDriver *> busDevices;
    std::vector<yarp::dev::PolyDriver *> nodeDevices;
    std::vector<roboticslab::SingleBusBroker *> brokers;

    roboticslab::SyncPeriodicThread * syncThread {nullptr};
};

#endif // __CAN_BUS_BROKER_HPP__
