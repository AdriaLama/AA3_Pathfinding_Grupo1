#include "SteeringBehaviors.h"
#include "Engine/Agent.hpp"
#include "Engine/World.hpp"
#include <algorithm>

// Seek Behavior"
Vector2 CalculateSeekVelocity(const Vector2& targetPosition, const Agent& agent)
{
    Vector2 DesiredVelocity = targetPosition - agent.position;
    DesiredVelocity = DesiredVelocity.normalized();
    DesiredVelocity = DesiredVelocity * agent.maxSpeed;
    return DesiredVelocity;
}

Vector2 CalculateSteeringForce(const Vector2& desiredVelocity, const Agent& agent)
{
    // Calculate VelocityDelta
    Vector2 VelDelta = desiredVelocity - agent.velocity;
    // Divide by MaxSpeed to get factor [-1, 1]
    VelDelta = VelDelta / agent.maxSpeed;
    // Scale this factor by MaxForce
    Vector2 SteeringForce = VelDelta * agent.maxForce;
    return SteeringForce;
}

// Seek
Steering Seek::GetSteering(const Agent& agent, const World&) const
{
    if (!agent.hasTarget) {
        return Steering();
    }
    Vector2 DesiredVelocity = CalculateSeekVelocity(agent.target, agent);
    return Steering(CalculateSteeringForce(DesiredVelocity, agent));
}

// [AA3 T3] PathFollowing: Seek al waypoint actual del camino del agente.
Steering PathFollowing::GetSteering(const Agent& agent, const World&) const
{
    if (agent.followingPath()) {
        Vector2 DesiredVelocity = CalculateSeekVelocity(agent.currentGoal(), agent);
        return Steering(CalculateSteeringForce(DesiredVelocity, agent));
    }
    if (!agent.hasTarget) {
        return Steering();
    }
    Vector2 DesiredVelocity = CalculateSeekVelocity(agent.target, agent);
    return Steering(CalculateSteeringForce(DesiredVelocity, agent));
}

// Arrive
Steering Arrive::GetSteering(const Agent& agent, const World&) const
{
    if (!agent.hasTarget) {
        return Steering();
    }
    float DistanceToTarget = distance(agent.target, agent.position);
    float ArriveSpeed = agent.maxSpeed;
    float SpeedFactor = 1.0f;
    if (DistanceToTarget < slowingRadius_)
        SpeedFactor = DistanceToTarget / slowingRadius_;
    ArriveSpeed *= SpeedFactor;

    Vector2 DesiredVelocity = (agent.target - agent.position).normalized() * ArriveSpeed;
    return Steering(CalculateSteeringForce(DesiredVelocity, agent));
}

// Separation
// Nota: no se cuenta el propio agente ni los soldados aun sin reclutar.
Steering Separation::GetSteering(const Agent& agent, const World& world) const
{
    int     neighborCount = 0;
    Vector2 separationVector;
    for (const Agent& other : world.agents)
    {
        if (&other == &agent || !other.recruited || other.team != agent.team) continue;   // [AA3 T4] solo el propio equipo
        if (distance(other.position, agent.position) < neighborRadius_)
        {
            separationVector += (agent.position - other.position);
            ++neighborCount;
        }
    }
    if (neighborCount == 0) {
        return Steering();
    }
    separationVector = separationVector / (float)neighborCount;
    Vector2 separationDirection = separationVector.normalized();
    return Steering(separationDirection);
}

// Cohesion
Steering Cohesion::GetSteering(const Agent& agent, const World& world) const
{
    int     neighborCount = 0;
    Vector2 averagePosition;
    for (const Agent& other : world.agents)
    {
        if (&other == &agent || !other.recruited || other.team != agent.team) continue;   // [AA3 T4] solo el propio equipo
        if (distance(other.position, agent.position) < neighborRadius_)
        {
            averagePosition += other.position;
            ++neighborCount;
        }
    }
    if (neighborCount == 0) {
        return Steering();
    }
    averagePosition = averagePosition / (float)neighborCount;
    averagePosition -= agent.position;
    Vector2 cohesionDirection = averagePosition.normalized();
    return Steering(cohesionDirection);
}

//Alignment
Steering Alignment::GetSteering(const Agent& agent, const World& world) const
{
    int     neighborCount = 0;
    Vector2 averageVelocity;
    for (const Agent& other : world.agents)
    {
        if (&other == &agent || !other.recruited || other.team != agent.team) continue;   // [AA3 T4] solo el propio equipo
        if (distance(other.position, agent.position) < neighborRadius_)
        {
            averageVelocity += other.velocity;
            ++neighborCount;
        }
    }
    if (neighborCount == 0) {
        return Steering();
    }
    averageVelocity = averageVelocity / (float)neighborCount;
    Vector2 alignmentDirection = averageVelocity.normalized();
    return Steering(alignmentDirection);
}


namespace {

    bool Obstacle_IntersectsSegment(const World& world, const Vector2& from, const Vector2& to,
        Vector2& intersectionPoint, Vector2& normalVector)
    {
        float   length = distance(from, to);
        float   step = world.tileSize / 8.0f;
        Vector2 dir = (to - from).normalized();
        int     prevX, prevY;
        world.worldToTile(from, prevX, prevY);
        for (float d = step; d <= length; d += step)
        {
            Vector2 p = from + dir * d;
            int tx, ty;
            world.worldToTile(p, tx, ty);
            if (!world.isWalkable(tx, ty))
            {
                intersectionPoint = p;
                if (tx != prevX) normalVector = Vector2((float)(prevX - tx), 0.0f);   // cara izquierda/derecha
                else             normalVector = Vector2(0.0f, (float)(prevY - ty));   // cara de arriba/abajo
                return true;
            }
            prevX = tx;
            prevY = ty;
        }
        return false;
    }

}

Steering ObstacleAvoidance::GetSteering(const Agent& agent, const World& world) const
{

    // [AA3 T3] currentGoal() = waypoint actual si hay camino, o agent.target si no
    // (identico a la AA1). Asi el rayo no apunta al destino final, que puede estar
    // detras de una pared (trampa en U) aunque el camino la rodee.
    Vector2 dir = agent.hasTarget ? (agent.currentGoal() - agent.position).normalized()
        : agent.velocity.normalized();
    if (dir.lengthSquared() < 1e-6f) {
        return Steering();
    }

    // Tres ray casts: el central y uno desde cada hombro del agente
    Vector2 side(-dir.y, dir.x);
    Vector2 intersectionPoint, normalVector;
    bool obstacleCollision = false;
    // [AA3 T3] Siguiendo un camino, el rayo no pasa del waypoint (+ el radio): las
    // casillas del camino estan libres, y mas alla del waypoint puede haber una
    // esquina de pared que no tiene nada que ver con el movimiento actual.
    float lookahead = avoidanceLookahead_;
    if (agent.followingPath()) {
        lookahead = std::min(lookahead, distance(agent.currentGoal(), agent.position) + agent.radius);
    }
    for (float s : { 0.0f, 1.0f, -1.0f })
    {
        Vector2 start = agent.position + side * (agent.radius * s);
        Vector2 raycastVector = start;
        raycastVector += dir * lookahead;
        obstacleCollision = Obstacle_IntersectsSegment(world, start, raycastVector,
            intersectionPoint, normalVector);
        if (obstacleCollision == true)
            break;
    }
    if (!obstacleCollision) {
        return Steering();
    }

    Vector2 alongWall(-normalVector.y, normalVector.x);
    float sideSign = agent.velocity.x * alongWall.x + agent.velocity.y * alongWall.y;
    if (sideSign * sideSign < 1.0f) {
        Vector2 toTarget = agent.currentGoal() - agent.position;
        sideSign = toTarget.x * alongWall.x + toTarget.y * alongWall.y;
    }
    if (sideSign < 0.0f) {
        alongWall = alongWall * -1.0f;
    }

    Vector2 avoidTarget = intersectionPoint;
    avoidTarget += normalVector * avoidanceDistance_;
    avoidTarget += alongWall * avoidanceDistance_;
    // steeringForce = Seek(avoidTarget);
    Vector2 DesiredVelocity = CalculateSeekVelocity(avoidTarget, agent);
    return Steering(CalculateSteeringForce(DesiredVelocity, agent));
}


void CompositeBehavior::Add(SteeringPtr behavior, float weight)
{
    children_.push_back({ behavior, weight });
}

void CompositeBehavior::Remove(const SteeringPtr& behavior)
{
    children_.erase(std::remove_if(children_.begin(), children_.end(),
        [&](const Child& c) { return c.behavior == behavior; }), children_.end());
}

//Weighted Blending
Steering WeightedBlending::GetSteering(const Agent& agent, const World& world) const
{
    // steeringForce_total = steering1 * weight1 + ... + steeringN * weightN;
    Vector2 steeringForce_total;
    for (const Child& c : children_)
    {
        steeringForce_total += c.behavior->GetSteering(agent, world).linear * c.weight;
    }
    steeringForce_total = steeringForce_total * finalFactor_;
    return Steering(steeringForce_total);
}

// Prioritized Weighted Sum
Steering PrioritizedList::GetSteering(const Agent& agent, const World& world) const
{
    for (const Child& group : children_)
    {
        Vector2 steeringForce = group.behavior->GetSteering(agent, world).linear;
        if (steeringForce.length() > priorityThreshold_)
            return Steering(steeringForce);
    }
    return Steering();   // ningun grupo tiene una fuerza significativa
}