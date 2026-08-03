#include "TrajectoryGenerator.h"

#include <algorithm>
#include <cmath>

TrajectoryGenerator::TrajectoryGenerator()
    : position_(0.0f),
      target_(0.0f),
      speed_(0.0f),
      maximumVelocity_(0.0f),
      acceleration_(0.0f),
      direction_(1.0f),
      active_(false)
{
}

void TrajectoryGenerator::start(float currentPosition,
                                float targetPosition,
                                float maximumVelocity,
                                float acceleration)
{
    position_ = currentPosition;
    target_ = targetPosition;
    speed_ = 0.0f;
    maximumVelocity_ = maximumVelocity;
    acceleration_ = acceleration;
    direction_ = targetPosition >= currentPosition ? 1.0f : -1.0f;
    active_ = std::fabs(targetPosition - currentPosition) > 0.5f;

    if (!active_)
    {
        position_ = target_;
    }
}

void TrajectoryGenerator::stop()
{
    speed_ = 0.0f;
    active_ = false;
}

float TrajectoryGenerator::update(float deltaSeconds)
{
    if (!active_ || deltaSeconds <= 0.0f)
    {
        return position_;
    }

    const float remaining = std::fabs(target_ - position_);
    const float brakingDistance =
        (speed_ * speed_) / (2.0f * acceleration_);

    if (remaining <= brakingDistance)
    {
        speed_ = std::max(0.0f, speed_ - acceleration_ * deltaSeconds);
    }
    else
    {
        speed_ = std::min(
            maximumVelocity_, speed_ + acceleration_ * deltaSeconds);
    }

    const float step = speed_ * deltaSeconds;
    if (step >= remaining || remaining <= 0.5f)
    {
        position_ = target_;
        speed_ = 0.0f;
        active_ = false;
        return position_;
    }

    position_ += direction_ * step;
    return position_;
}

bool TrajectoryGenerator::active() const
{
    return active_;
}

float TrajectoryGenerator::velocity() const
{
    return active_ ? direction_ * speed_ : 0.0f;
}
