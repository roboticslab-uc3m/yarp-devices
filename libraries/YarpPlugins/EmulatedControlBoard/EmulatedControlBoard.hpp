// -*- mode:C++; tab-width:4; c-basic-offset:4; indent-tabs-mode:nil -*-

#ifndef __EMULATED_CONTROL_BOARD_HPP__
#define __EMULATED_CONTROL_BOARD_HPP__

#include <mutex>
#include <vector>

#include <yarp/os/PeriodicThread.h>

#include <yarp/dev/DeviceDriver.h>
#include <yarp/dev/IControlLimits.h>
#include <yarp/dev/IControlMode.h>
#include <yarp/dev/IEncodersTimed.h>
#include <yarp/dev/IPositionControl.h>
#include <yarp/dev/IPositionDirect.h>
#include <yarp/dev/IVelocityControl.h>
#include <yarp/dev/PolyDriver.h>

#include "EmulatedControlBoard_ParamsParser.h"

#define CHECK_JOINT(j) do { if ((j) < 0 || (j) >= m_axes) return yarp::dev::ReturnValue_error_input_out_of_bounds; } while (0)

/**
 * @ingroup YarpPlugins
 * @defgroup EmulatedControlBoard
 * @brief Contains EmulatedControlBoard.
 */

/**
 * @ingroup EmulatedControlBoard
 * @brief Implements several motor interfaces.
 */
class EmulatedControlBoard : public yarp::dev::DeviceDriver,
                             public yarp::dev::IControlLimits,
                             public yarp::dev::IControlMode,
                             public yarp::dev::IEncodersTimed,
                             public yarp::dev::IPositionControl,
                             public yarp::dev::IPositionDirect,
                             public yarp::dev::IVelocityControl,
                             public yarp::os::PeriodicThread,
                             public EmulatedControlBoard_ParamsParser
{
public:
    // Set the thread period in the class constructor
    EmulatedControlBoard() : yarp::os::PeriodicThread(1.0) {} // In seconds

    // ------- IPositionControl declarations. Implementation in IPositionControlImpl.cpp -------
    yarp::dev::ReturnValue getAxes(std::size_t & ax) override;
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
    yarp::dev::ReturnValue stop(int n_joint, const int * joints) override;
    yarp::dev::ReturnValue getTargetPosition(int joint, double * ref) override;
    yarp::dev::ReturnValue getTargetPositions(double * refs) override;
    yarp::dev::ReturnValue getTargetPositions(int n_joint, const int * joints, double * refs) override;

    // ------- IPositionDirect declarations. Implementation in IPositionDirectImpl.cpp -------
    yarp::dev::ReturnValue setPosition(int j, double ref) override;
    yarp::dev::ReturnValue setPositions(int n_joint, const int * joints, const double * refs) override;
    yarp::dev::ReturnValue setPositions(const double * refs) override;
    yarp::dev::ReturnValue getRefPosition(int joint, double * ref) override;
    yarp::dev::ReturnValue getRefPositions(double * refs) override;
    yarp::dev::ReturnValue getRefPositions(int n_joint, const int * joints, double * refs) override;

    // ---------- IEncodersTimed Declarations. Implementation in IEncoderImpl.cpp ----------
    yarp::dev::ReturnValue resetEncoder(int j) override;
    yarp::dev::ReturnValue resetEncoders() override;
    yarp::dev::ReturnValue setEncoder(int j, double val) override;
    yarp::dev::ReturnValue setEncoders(const double * vals) override;
    yarp::dev::ReturnValue getEncoder(int j, double * v) override;
    yarp::dev::ReturnValue getEncoders(double * encs) override;
    yarp::dev::ReturnValue getEncodersTimed(double * encs, double * time) override;
    yarp::dev::ReturnValue getEncoderTimed(int j, double * encs, double * time) override;
    yarp::dev::ReturnValue getEncoderSpeed(int j, double * sp) override;
    yarp::dev::ReturnValue getEncoderSpeeds(double * spds) override;
    yarp::dev::ReturnValue getEncoderAcceleration(int j, double * spds) override;
    yarp::dev::ReturnValue getEncoderAccelerations(double * accs) override;

    // --------- IVelocityControl Declarations. Implementation in IVelocityControlImpl.cpp ---------
    yarp::dev::ReturnValue velocityMove(int j, double sp) override;
    yarp::dev::ReturnValue velocityMove(const double * sp) override;
    yarp::dev::ReturnValue velocityMove(int n_joint, const int * joints, const double * spds) override;
    yarp::dev::ReturnValue getTargetVelocity(int joint, double * vel) override;
    yarp::dev::ReturnValue getTargetVelocities(double * vels) override;
    yarp::dev::ReturnValue getTargetVelocities(int n_joint, const int * joints, double * vels) override;

    // --------- IControlLimits Declarations. Implementation in IControlLimitsImpl.cpp ---------
    yarp::dev::ReturnValue setPosLimits(int axis, double min, double max) override;
    yarp::dev::ReturnValue getPosLimits(int axis, double * min, double * max) override;
    yarp::dev::ReturnValue setVelLimits(int axis, double min, double max) override;
    yarp::dev::ReturnValue getVelLimits(int axis, double * min, double * max) override;

    // --------- IControlMode Declarations. Implementation in IControlModeImpl.cpp ---------
    yarp::dev::ReturnValue getAvailableControlModes(int j, std::vector<yarp::dev::SelectableControlModeEnum> & avail) override;
    yarp::dev::ReturnValue getControlMode(int j, yarp::dev::ControlModeEnum & mode) override;
    yarp::dev::ReturnValue getControlModes(std::vector<yarp::dev::ControlModeEnum> & modes) override;
    yarp::dev::ReturnValue getControlModes(const std::vector<int> & joints, std::vector<yarp::dev::ControlModeEnum> & modes) override;
    yarp::dev::ReturnValue setControlMode(int j, yarp::dev::SelectableControlModeEnum mode) override;
    yarp::dev::ReturnValue setControlModes(const std::vector<int> & joints, const std::vector<yarp::dev::SelectableControlModeEnum> & modes) override;
    yarp::dev::ReturnValue setControlModes(const std::vector<yarp::dev::SelectableControlModeEnum> & modes) override;

    // -------- DeviceDriver declarations. Implementation in DeviceDriverImpl.cpp --------
    bool open(yarp::os::Searchable & config) override;
    bool close() override;

    // -------- PeriodicThread declarations. Implementation in PeriodicThreadImpl.cpp --------
    bool threadInit() override;
    void run() override;

protected:
    // ----- Shared Area Funcion declarations. Implementation in SharedArea.cpp -----
    void setEncRaw(const int index, const double position);
    void setEncsRaw(const std::vector<double> & positions);

    double getEncRaw(const int index);
    std::vector<double> getEncsRaw();

    double getEncExposed(const int index);
    std::vector<double> getEncsExposed();

private:
    enum jmc_state { NOT_CONTROLLING, POSITION_MOVE, RELATIVE_MOVE, VELOCITY_MOVE };

    yarp::conf::vocab32_t controlMode {0};
    double lastTime {0.0};

    std::mutex encRawMutex; // SharedArea

    std::vector<jmc_state> jointStatus;

    std::vector<double> encRaw;
    std::vector<double> refAcc; // Exposed.
    std::vector<double> targetExposed; // Exposed.
    std::vector<double> velRaw;
};

#endif // __EMULATED_CONTROL_BOARD_HPP__
