#include "MotionController.h"

#include <Arduino.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>

namespace
{
constexpr size_t ACTUATOR_6_INDEX = 5;
}

MotionController::MotionController()
    : actuators_{
          Actuator(ACTUATOR_CONFIGS[0].rpwmPin,
                   ACTUATOR_CONFIGS[0].lpwmPin,
                   ACTUATOR_CONFIGS[0].potPin),
          Actuator(ACTUATOR_CONFIGS[1].rpwmPin,
                   ACTUATOR_CONFIGS[1].lpwmPin,
                   ACTUATOR_CONFIGS[1].potPin),
          Actuator(ACTUATOR_CONFIGS[2].rpwmPin,
                   ACTUATOR_CONFIGS[2].lpwmPin,
                   ACTUATOR_CONFIGS[2].potPin),
          Actuator(ACTUATOR_CONFIGS[3].rpwmPin,
                   ACTUATOR_CONFIGS[3].lpwmPin,
                   ACTUATOR_CONFIGS[3].potPin),
          Actuator(ACTUATOR_CONFIGS[4].rpwmPin,
                   ACTUATOR_CONFIGS[4].lpwmPin,
                   ACTUATOR_CONFIGS[4].potPin),
          Actuator(ACTUATOR_CONFIGS[5].rpwmPin,
                   ACTUATOR_CONFIGS[5].lpwmPin,
                   ACTUATOR_CONFIGS[5].potPin)},
      currentPositionADC_{},
      targetPositionADC_{},
      controlTargetADC_{},
      targetValid_{},
      manualPWMActive_{},
      manualPWMOutput_{},
      state_{},
      status_{},
      trajectories_{},
      trajectoryMaximumVelocity_{},
      fault_(FaultCode::None),
      controllerState_(ControllerState::Startup),
      controlAlgorithm_(),
      homePositionADC_(0),
      homed_(false),
      lastTrajectoryUpdateMicros_(0)
{
    state_.fill(MotionState::Idle);
    status_.fill(
        {0, 0, false, MotionState::Idle, 0, FaultCode::None, false});
}

void MotionController::initialize()
{
    for (size_t i = 0; i < NUM_ACTUATORS; ++i)
    {
        if (ACTUATOR_CONFIGS[i].configured)
        {
            actuators_[i].initialize();
        }
    }

    lastTrajectoryUpdateMicros_ = micros();
    controllerState_ = ControllerState::Idle;
}

bool MotionController::home()
{
    if (hasFault())
    {
        return false;
    }

    constexpr size_t actuator = ACTUATOR_6_INDEX;

    controllerState_ = ControllerState::Homing;
    clearTarget(actuator);
    state_[actuator] = MotionState::Moving;
    actuators_[actuator].drive(-HOMING_PWM);

    do
    {
        currentPositionADC_[actuator] =
            actuators_[actuator].readPositionADC();
    }
    while (currentPositionADC_[actuator] >
           ACTUATOR_CONFIGS[actuator].minADC);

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

bool MotionController::moveToPosition(size_t actuatorId, int targetADC)
{
    if (actuatorId < 1 || actuatorId > NUM_ACTUATORS)
    {
        return false;
    }

    const size_t axis = actuatorId - 1;

    if (!ACTUATOR_CONFIGS[axis].configured)
    {
        return false;
    }

    // MOVE always returns this axis to closed-loop position control.
    manualPWMActive_[axis] = false;
    manualPWMOutput_[axis] = 0;
    currentPositionADC_[axis] = actuators_[axis].readPositionADC();
    Serial.println("MOVE COMMAND RECEIVED");
    setTargetPositionADC(axis, targetADC);

    const float actuatorSpan = static_cast<float>(
        ACTUATOR_CONFIGS[axis].maxADC -
        ACTUATOR_CONFIGS[axis].minADC);
    const float maximumVelocity =
        actuatorSpan /
        (TRAJECTORY_FULL_STROKE_SECONDS - TRAJECTORY_RAMP_SECONDS);
    const float acceleration =
        maximumVelocity / TRAJECTORY_RAMP_SECONDS;

    trajectoryMaximumVelocity_[axis] = maximumVelocity;
    controlTargetADC_[axis] = currentPositionADC_[axis];
    trajectories_[axis].start(
        static_cast<float>(currentPositionADC_[axis]),
        static_cast<float>(targetADC),
        maximumVelocity,
        acceleration);
    controllerState_ = ControllerState::Moving;

    return true;
}

bool MotionController::setManualPWM(size_t actuatorId, int pwm)
{
    if (actuatorId < 1 || actuatorId > NUM_ACTUATORS ||
        pwm < -255 || pwm > 255)
    {
        return false;
    }

    const size_t axis = actuatorId - 1;

    if (!ACTUATOR_CONFIGS[axis].configured)
    {
        return false;
    }

    // Manual mode is only for calibration, testing, and maintenance.
    // It deliberately bypasses position conversion and closed-loop control.
    clearTarget(axis);
    manualPWMActive_[axis] = true;
    manualPWMOutput_[axis] = pwm;
    state_[axis] = MotionState::Stopped;
    actuators_[axis].drive(pwm);
    refreshStatus(axis, pwm);

    return true;
}

void MotionController::stop(size_t actuatorId)
{
    if (actuatorId < 1 || actuatorId > NUM_ACTUATORS)
    {
        return;
    }

    const size_t axis = actuatorId - 1;

    if (!ACTUATOR_CONFIGS[axis].configured)
    {
        return;
    }

    actuators_[axis].drive(0);
    manualPWMActive_[axis] = false;
    manualPWMOutput_[axis] = 0;
    clearTarget(axis);
    state_[axis] = MotionState::Stopped;
}

void MotionController::stopAll()
{
    Serial.println("STOP COMMAND RECEIVED");

    for (size_t i = 0; i < NUM_ACTUATORS; ++i)
    {
        stop(i + 1);
    }

    controllerState_ = ControllerState::Idle;
}

void MotionController::update()
{
    if (hasFault())
    {
        return;
    }

    const uint32_t nowMicros = micros();
    float deltaSeconds = static_cast<float>(
        nowMicros - lastTrajectoryUpdateMicros_) / 1000000.0f;
    lastTrajectoryUpdateMicros_ = nowMicros;
    deltaSeconds = std::min(deltaSeconds, 0.05f);

    for (size_t i = 0; i < NUM_ACTUATORS; ++i)
    {
        if (!ACTUATOR_CONFIGS[i].configured)
        {
            continue;
        }

        long adcSum = 0;
        for (size_t sample = 0; sample < POSITION_ADC_SAMPLES; ++sample)
        {
            adcSum += actuators_[i].readPositionADC();
        }
        currentPositionADC_[i] = static_cast<int>(
            (adcSum + static_cast<long>(POSITION_ADC_SAMPLES / 2)) /
            static_cast<long>(POSITION_ADC_SAMPLES));

        if (manualPWMActive_[i])
        {
            // Keep applying direct PWM until PWM, MOVE, or STOP changes it.
            actuators_[i].drive(manualPWMOutput_[i]);
            state_[i] = MotionState::Stopped;
            refreshStatus(i, manualPWMOutput_[i]);
            continue;
        }

        if (hasTarget(i))
        {
            if (trajectories_[i].active())
            {
                controlTargetADC_[i] = static_cast<int>(std::lround(
                    trajectories_[i].update(deltaSeconds)));
            }
            else
            {
                controlTargetADC_[i] = targetPositionADC_[i];
            }
        }

        const bool trajectoryActive = trajectories_[i].active();
        const float desiredVelocity = trajectories_[i].velocity();

        const int positionError =
            controlTargetADC_[i] - currentPositionADC_[i];

        // Once reached, retain the target and hold the motor stopped until
        // drift exceeds the wider restart threshold. This hysteresis prevents
        // ADC noise from rapidly switching the motor on and off.
        if (hasTarget(i) &&
            !trajectoryActive &&
            state_[i] == MotionState::TargetReached &&
            std::abs(positionError) < POSITION_RESTART_ERROR_ADC)
        {
            actuators_[i].drive(0);
            controllerState_ = ControllerState::Idle;
            refreshStatus(i, 0);
            continue;
        }

        if (!hasTarget(i))
        {
            actuators_[i].drive(0);
            state_[i] = MotionState::Idle;
            controllerState_ = ControllerState::Idle;
            refreshStatus(i, 0);
            continue;
        }

        const int absoluteError = std::abs(positionError);

        const bool movingTowardMinimum =
            positionError < 0 &&
            currentPositionADC_[i] <= ACTUATOR_CONFIGS[i].minADC;
        const bool movingTowardMaximum =
            positionError > 0 &&
            currentPositionADC_[i] >= ACTUATOR_CONFIGS[i].maxADC;

        if (movingTowardMinimum || movingTowardMaximum)
        {
            actuators_[i].drive(0);
            clearTarget(i);
            state_[i] = MotionState::Stopped;
            controllerState_ = ControllerState::Idle;
            refreshStatus(i, 0);
            continue;
        }

        if (!trajectoryActive &&
            absoluteError <= POSITION_TOLERANCE_ADC)
        {
            actuators_[i].drive(0);
            state_[i] = MotionState::TargetReached;
            controllerState_ = ControllerState::Idle;
            refreshStatus(i, 0);
            continue;
        }

        const int output = controlAlgorithm_.computeOutput(
            currentPositionADC_[i],
            controlTargetADC_[i],
            targetValid_[i],
            desiredVelocity,
            trajectoryMaximumVelocity_[i]);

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
            // Keep the target active so position control can correct any
            // later settling, backlash, or externally applied movement.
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
    trajectories_[actuator].stop();
}

MotionState MotionController::state(size_t actuator) const
{
    return state_[actuator];
}

const MotionStatus& MotionController::status(size_t actuatorId) const
{
    return status_[actuatorId - 1];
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
        if (ACTUATOR_CONFIGS[i].configured)
        {
            actuators_[i].drive(0);
        }

        clearTarget(i);
        manualPWMActive_[i] = false;
        manualPWMOutput_[i] = 0;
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
