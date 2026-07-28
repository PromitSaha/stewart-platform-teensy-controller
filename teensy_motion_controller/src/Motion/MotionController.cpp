#include "MotionController.h"

#include <Arduino.h>

MotionController::MotionController()
    : actuators_{
          Actuator(MOTOR0_RPWM,
                   MOTOR0_LPWM,
                   MOTOR0_REN,
                   MOTOR0_LEN,
                   MOTOR0_POT)},
      currentPositionADC_{},
      targetPositionADC_{},
      targetValid_{},
      state_{},
      status_{},
      fault_(FaultCode::None),
      controllerState_(ControllerState::Startup),
      controlAlgorithm_(),
      homePositionADC_(0),
      homed_(false)
{
    state_.fill(MotionState::Idle);
    status_.fill(
        {0, 0, false, MotionState::Idle, 0, FaultCode::None, false});
}

void MotionController::initialize()
{
    for (size_t i = 0; i < NUM_ACTUATORS; ++i)
    {
        actuators_[i].initialize();
    }

    controllerState_ = ControllerState::Idle;
}

bool MotionController::home()
{
    if (hasFault())
    {
        return false;
    }

    constexpr size_t actuator = 0;

    controllerState_ = ControllerState::Homing;
    clearTarget(actuator);
    state_[actuator] = MotionState::Moving;
    actuators_[actuator].drive(-HOMING_PWM);

    do
    {
        currentPositionADC_[actuator] =
            actuators_[actuator].readPositionADC();
    }
    while (currentPositionADC_[actuator] > ACTUATOR_MIN_ADC);

    actuators_[actuator].drive(0);
    homePositionADC_ = currentPositionADC_[actuator];
    homed_ = true;
    state_[actuator] = MotionState::TargetReached;
    controllerState_ = ControllerState::Idle;
    refreshStatus(actuator, 0);

    return true;
}

bool MotionController::isHomed() const
{
    return homed_;
}

bool MotionController::moveToPosition(size_t axis, int targetADC)
{
    if (axis >= NUM_ACTUATORS)
    {
        return false;
    }

    Serial.println("MOVE COMMAND RECEIVED");
    setTargetPositionADC(axis, targetADC);
    controllerState_ = ControllerState::Moving;

    return true;
}

void MotionController::stop(size_t axis)
{
    if (axis >= NUM_ACTUATORS)
    {
        return;
    }

    actuators_[axis].drive(0);
    clearTarget(axis);
    state_[axis] = MotionState::Stopped;
}

void MotionController::stopAll()
{
    Serial.println("STOP COMMAND RECEIVED");

    for (size_t i = 0; i < NUM_ACTUATORS; ++i)
    {
        stop(i);
    }

    controllerState_ = ControllerState::Idle;
}

void MotionController::update()
{
    if (hasFault())
    {
        return;
    }

    for (size_t i = 0; i < NUM_ACTUATORS; ++i)
    {
        currentPositionADC_[i] = actuators_[i].readPositionADC();

        const int output = controlAlgorithm_.computeOutput(
            currentPositionADC_[i],
            targetPositionADC_[i],
            targetValid_[i]);

        if (!hasTarget(i))
        {
            actuators_[i].drive(output);
            state_[i] = MotionState::Idle;
            controllerState_ = ControllerState::Idle;
            refreshStatus(i, output);
            continue;
        }

        const bool movingTowardMinimum =
            output < 0 && currentPositionADC_[i] <= ACTUATOR_MIN_ADC;
        const bool movingTowardMaximum =
            output > 0 && currentPositionADC_[i] >= ACTUATOR_MAX_ADC;

        if (movingTowardMinimum || movingTowardMaximum)
        {
            actuators_[i].drive(0);
            clearTarget(i);
            state_[i] = MotionState::Stopped;
            controllerState_ = ControllerState::Idle;
            refreshStatus(i, 0);
            continue;
        }

        actuators_[i].drive(output);

        if (output > 0)
        {
            state_[i] = MotionState::Moving;
            controllerState_ = ControllerState::Moving;
            refreshStatus(i, output);
        }
        else if (output < 0)
        {
            state_[i] = MotionState::Moving;
            controllerState_ = ControllerState::Moving;
            refreshStatus(i, output);
        }
        else
        {
            clearTarget(i);
            state_[i] = MotionState::TargetReached;
            controllerState_ = ControllerState::Idle;
            refreshStatus(i, output);
        }
    }
}

int MotionController::currentPositionADC(size_t actuator) const
{
    return currentPositionADC_[actuator];
}

void MotionController::setTargetPositionADC(size_t actuator, int target)
{
    targetPositionADC_[actuator] = target;
    targetValid_[actuator] = true;
}

bool MotionController::hasTarget(size_t actuator) const
{
    return targetValid_[actuator];
}

int MotionController::targetPositionADC(size_t actuator) const
{
    return targetPositionADC_[actuator];
}

void MotionController::clearTarget(size_t actuator)
{
    targetValid_[actuator] = false;
}

MotionState MotionController::state(size_t actuator) const
{
    return state_[actuator];
}

const MotionStatus& MotionController::status(size_t actuator) const
{
    return status_[actuator];
}

void MotionController::setFault(FaultCode fault)
{
    if (fault == FaultCode::None)
    {
        clearFault();
        return;
    }

    fault_ = fault;
    controllerState_ = ControllerState::Faulted;

    for (size_t i = 0; i < NUM_ACTUATORS; ++i)
    {
        actuators_[i].drive(0);
        clearTarget(i);
        state_[i] = MotionState::Stopped;
        refreshStatus(i, 0);
    }
}

void MotionController::clearFault()
{
    fault_ = FaultCode::None;
    controllerState_ = ControllerState::Startup;

    for (size_t i = 0; i < NUM_ACTUATORS; ++i)
    {
        refreshStatus(i, 0);
    }
}

bool MotionController::hasFault() const
{
    return controllerState_ == ControllerState::Faulted;
}

FaultCode MotionController::fault() const
{
    return fault_;
}

ControllerState MotionController::controllerState() const
{
    return controllerState_;
}

bool MotionController::isBusy() const
{
    return false;
}

void MotionController::refreshStatus(size_t actuator, int driveOutputPWM)
{
    status_[actuator].currentPositionADC = currentPositionADC_[actuator];
    status_[actuator].targetPositionADC = targetPositionADC_[actuator];
    status_[actuator].targetValid = targetValid_[actuator];
    status_[actuator].state = state_[actuator];
    status_[actuator].driveOutputPWM = driveOutputPWM;
    status_[actuator].fault = fault_;
    status_[actuator].faultActive = hasFault();
}
