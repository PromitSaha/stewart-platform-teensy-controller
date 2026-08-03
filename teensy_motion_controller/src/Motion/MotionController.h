#pragma once

#include <array>

#include "../Config.h"
#include "Actuator.h"
#include "ControlAlgorithm.h"
#include "TrajectoryGenerator.h"

enum class MotionState
{
    Idle,
    Moving,
    TargetReached,
    Stopped
};

enum class ControllerState
{
    Startup,
    Homing,
    Idle,
    Moving,
    Faulted
};

enum class FaultCode
{
    None,
    SensorFailure,
    TravelLimit,
    Stall,
    Timeout,
    InvalidTarget,
    EmergencyStop
};

struct MotionStatus
{
    int currentPositionADC;
    int targetPositionADC;
    bool targetValid;
    MotionState state;
    int driveOutputPWM;
    FaultCode fault;
    bool faultActive;
};

class MotionController
{
public:
    MotionController();

    void initialize();

    bool home();

    bool isHomed() const;

    bool moveToPosition(size_t actuatorId, int targetADC);

    bool setManualPWM(size_t actuatorId, int pwm);

    void stop(size_t actuatorId);

    void stopAll();

    void update();

    int currentPositionADC(size_t actuator) const;

    void setTargetPositionADC(size_t actuator, int target);

    bool hasTarget(size_t actuator) const;

    int targetPositionADC(size_t actuator) const;

    void clearTarget(size_t actuator);

    MotionState state(size_t actuator) const;

    const MotionStatus& status(size_t actuatorId) const;

    void setFault(FaultCode fault);

    void clearFault();

    bool hasFault() const;

    FaultCode fault() const;

    ControllerState controllerState() const;

    bool isBusy() const;

private:
    std::array<Actuator, NUM_ACTUATORS> actuators_;
    std::array<int, NUM_ACTUATORS> currentPositionADC_;
    std::array<int, NUM_ACTUATORS> targetPositionADC_;
    std::array<int, NUM_ACTUATORS> controlTargetADC_;
    std::array<bool, NUM_ACTUATORS> targetValid_;
    std::array<bool, NUM_ACTUATORS> manualPWMActive_;
    std::array<int, NUM_ACTUATORS> manualPWMOutput_;
    std::array<MotionState, NUM_ACTUATORS> state_;
    std::array<MotionStatus, NUM_ACTUATORS> status_;
    std::array<TrajectoryGenerator, NUM_ACTUATORS> trajectories_;
    std::array<float, NUM_ACTUATORS> trajectoryMaximumVelocity_;
    FaultCode fault_;
    ControllerState controllerState_;
    ControlAlgorithm controlAlgorithm_;
    int homePositionADC_;
    bool homed_;
    uint32_t lastTrajectoryUpdateMicros_;

    void refreshStatus(size_t actuator, int driveOutputPWM);
};
