#ifndef ENGINE_STEERING_BEHAVIORS_HPP
#define ENGINE_STEERING_BEHAVIORS_HPP
#include <memory>
#include <vector>
#include "Engine/Vector2.hpp"

class Agent;
class World;

struct Steering
{
    Vector2 linear;

    Steering() = default;
    explicit Steering(const Vector2& linear) : linear(linear) {}
};

class SteeringBehavior
{
public:
    virtual ~SteeringBehavior() = default;
    virtual Steering GetSteering(const Agent& agent, const World& world) const = 0;
};
using SteeringPtr = std::shared_ptr<SteeringBehavior>;



Vector2 CalculateSeekVelocity(const Vector2& targetPosition, const Agent& agent);

Vector2 CalculateSteeringForce(const Vector2& desiredVelocity, const Agent& agent);


class Seek final : public SteeringBehavior
{
public:
    Steering GetSteering(const Agent& agent, const World& world) const override;
};


// [AA3 T3] Sigue el camino del agente (Agent::path): Seek al waypoint actual.
// Sin camino (o al acabarlo) se comporta como Seek a agent.target.
class PathFollowing final : public SteeringBehavior
{
public:
    Steering GetSteering(const Agent& agent, const World& world) const override;
};


class Arrive final : public SteeringBehavior
{
public:
    explicit Arrive(float slowingRadius) : slowingRadius_(slowingRadius) {}
    Steering GetSteering(const Agent& agent, const World& world) const override;
private:
    float slowingRadius_;
};


class Separation final : public SteeringBehavior
{
public:
    explicit Separation(float neighborRadius) : neighborRadius_(neighborRadius) {}
    Steering GetSteering(const Agent& agent, const World& world) const override;
private:
    float neighborRadius_;
};


class Cohesion final : public SteeringBehavior
{
public:
    explicit Cohesion(float neighborRadius) : neighborRadius_(neighborRadius) {}
    Steering GetSteering(const Agent& agent, const World& world) const override;
private:
    float neighborRadius_;
};


class Alignment final : public SteeringBehavior
{
public:
    explicit Alignment(float neighborRadius) : neighborRadius_(neighborRadius) {}
    Steering GetSteering(const Agent& agent, const World& world) const override;
private:
    float neighborRadius_;
};

class ObstacleAvoidance final : public SteeringBehavior
{
public:
    ObstacleAvoidance(float avoidanceLookahead, float avoidanceDistance)
        : avoidanceLookahead_(avoidanceLookahead), avoidanceDistance_(avoidanceDistance) {
    }
    Steering GetSteering(const Agent& agent, const World& world) const override;
private:
    float avoidanceLookahead_;   // longitud del ray cast
    float avoidanceDistance_;    // distancia del avoidTarget a la pared
};

// Composite: guarda los hijos (hojas u otros composites) con su peso.
class CompositeBehavior : public SteeringBehavior
{
public:
    void Add(SteeringPtr behavior, float weight = 1.0f);
    void Remove(const SteeringPtr& behavior);

protected:
    struct Child
    {
        SteeringPtr behavior;
        float       weight;   // solo lo usa WeightedBlending
    };
    std::vector<Child> children_;
};

class WeightedBlending final : public CompositeBehavior
{
public:
    explicit WeightedBlending(float finalFactor = 1.0f) : finalFactor_(finalFactor) {}
    Steering GetSteering(const Agent& agent, const World& world) const override;
private:
    float finalFactor_;
};

class PrioritizedList final : public CompositeBehavior
{
public:
    explicit PrioritizedList(float priorityThreshold) : priorityThreshold_(priorityThreshold) {}
    Steering GetSteering(const Agent& agent, const World& world) const override;
private:
    float priorityThreshold_;
};

#endif