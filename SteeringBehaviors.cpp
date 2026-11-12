// ARCHIVO: steering behaviors (implementacion), siguiendo las diapositivas del Tema 2.
#include "SteeringBehaviors.h"
#include "Engine/Agent.hpp"
#include "Engine/World.hpp"
#include <algorithm>

// ---------------------------------------------------------------------------
// Funciones de las diapositivas
// ---------------------------------------------------------------------------

// C03 "Repas: Seek Behavior"
Vector2 CalculateSeekVelocity(const Vector2& targetPosition, const Agent& agent)
{
    Vector2 DesiredVelocity = targetPosition - agent.position;
    DesiredVelocity = DesiredVelocity.normalized();
    DesiredVelocity = DesiredVelocity * agent.maxSpeed;
    return DesiredVelocity;
}

// C03 "Repas: Steering Behavior Structure"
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

// ---------------------------------------------------------------------------
// Hojas
// ---------------------------------------------------------------------------

// [Tarea 2/4] Seek
Steering Seek::GetSteering(const Agent& agent, const World&) const
{
    if (!agent.hasTarget) {
        return Steering();
    }
    Vector2 DesiredVelocity = CalculateSeekVelocity(agent.target, agent);
    return Steering(CalculateSteeringForce(DesiredVelocity, agent));
}

// [Tarea 2/4] Arrive (C03 "Repas: Arrive Behavior")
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

    // "Despres fer Seek amb ArriveSpeed en comptes de MaxSpeed!"
    Vector2 DesiredVelocity = (agent.target - agent.position).normalized() * ArriveSpeed;
    return Steering(CalculateSteeringForce(DesiredVelocity, agent));
}

// [Tarea 3] Separation (C02 "Floc Separation")
// Nota: no se cuenta el propio agente ni los soldados aun sin reclutar.
Steering Separation::GetSteering(const Agent& agent, const World& world) const
{
    int     neighborCount = 0;
    Vector2 separationVector;
    for (const Agent& other : world.agents)
    {
        if (&other == &agent || !other.recruited) continue;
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

// [Tarea 3] Cohesion (C02 "Floc Cohesion")
Steering Cohesion::GetSteering(const Agent& agent, const World& world) const
{
    int     neighborCount = 0;
    Vector2 averagePosition;
    for (const Agent& other : world.agents)
    {
        if (&other == &agent || !other.recruited) continue;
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

// [Tarea 3] Alignment (C02 "Floc Alignment")
Steering Alignment::GetSteering(const Agent& agent, const World& world) const
{
    int     neighborCount = 0;
    Vector2 averageVelocity;
    for (const Agent& other : world.agents)
    {
        if (&other == &agent || !other.recruited) continue;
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

// [Tarea 4] Obstacle Avoidance (C02 "Collision Avoidance" con murs/objectes rectangulars)
namespace {

    // Obstacle_IntersectsSegment para nuestro mapa: los obstaculos son casillas
    // cuadradas bloqueadas. Se recorre el segmento a pasos pequenos; en la
    // primera casilla bloqueada se devuelve el punto de choque y la normal de
    // la cara por la que se ha entrado.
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

} // namespace

Steering ObstacleAvoidance::GetSteering(const Agent& agent, const World& world) const
{
    // Direccion del ray cast: hacia el objetivo (si no hay, segun la velocidad).
    // Con la velocidad, al frenar delante del muro el rayo pasaba a mirar hacia
    // atras, el esquive se apagaba y el Seek lo devolvia al muro: se quedaba
    // vibrando entre los dos comportamientos.
    Vector2 dir = agent.hasTarget ? (agent.target - agent.position).normalized()
        : agent.velocity.normalized();
    if (dir.lengthSquared() < 1e-6f) {
        return Steering();
    }

    // Tres ray casts: el central y uno desde cada hombro del agente
    // ("Un sol ray cast rarament sera una bona solucio", C02).
    Vector2 side(-dir.y, dir.x);
    Vector2 intersectionPoint, normalVector;
    bool obstacleCollision = false;
    for (float s : { 0.0f, 1.0f, -1.0f })
    {
        Vector2 start = agent.position + side * (agent.radius * s);
        Vector2 raycastVector = start;
        raycastVector += dir * avoidanceLookahead_;
        obstacleCollision = Obstacle_IntersectsSegment(world, start, raycastVector,
            intersectionPoint, normalVector);
        if (obstacleCollision == true)
            break;
    }
    if (!obstacleCollision) {
        return Steering();
    }

    // avoidTarget = intersectionPoint + normalVector * avoidanceDistance (C02),
    // y ademas desplazado a lo largo de la pared para rodearla. El lado es hacia
    // donde ya se mueve el agente (asi no cambia de idea cada frame); si aun no
    // se mueve hacia ningun lado, hacia el lado del objetivo.
    Vector2 alongWall(-normalVector.y, normalVector.x);
    float sideSign = agent.velocity.x * alongWall.x + agent.velocity.y * alongWall.y;
    if (sideSign * sideSign < 1.0f) {
        Vector2 toTarget = agent.target - agent.position;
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

// ---------------------------------------------------------------------------
// Composites
// ---------------------------------------------------------------------------

void CompositeBehavior::Add(SteeringPtr behavior, float weight)
{
    children_.push_back({ behavior, weight });
}

void CompositeBehavior::Remove(const SteeringPtr& behavior)
{
    children_.erase(std::remove_if(children_.begin(), children_.end(),
        [&](const Child& c) { return c.behavior == behavior; }), children_.end());
}

// [Tarea 2] Weighted Blending (C03)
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

// [Tarea 2] Prioritized Weighted Sum (C03)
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