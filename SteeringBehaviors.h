#ifndef ENGINE_STEERING_BEHAVIORS_HPP
#define ENGINE_STEERING_BEHAVIORS_HPP
#include <memory>
#include <vector>
#include "Engine/Vector2.hpp"

class Agent;   // declaraciones adelantadas: Agent.hpp incluye este header
class World;

// ARCHIVO: jerarquia de steering behaviors con el patron Composite (tarea 2).
// Todo sigue las diapositivas del Tema 2 (T02.C01, C02 y C03).
//
// UML del enunciado:
//   SteeringBehavior            + GetSteering(agent): Steering
//     |- Seek, Arrive, Separation, Alignment, Cohesion, ObstacleAvoidance  (hojas)
//     |- CompositeBehavior      + Add(b), Remove(b), GetSteering(agent)
//          |- WeightedBlending  (suma ponderada)
//          |- PrioritizedList   (Prioritized Weighted Sum)

// Resultado de un steering behavior: la fuerza que quiere aplicar.
struct Steering
{
    Vector2 linear;   // SteeringForce

    Steering() = default;
    explicit Steering(const Vector2& linear) : linear(linear) {}
};

// [Tarea 2] Interfaz comun: hojas y composites se usan igual.
class SteeringBehavior
{
public:
    virtual ~SteeringBehavior() = default;
    virtual Steering GetSteering(const Agent& agent, const World& world) const = 0;
};
using SteeringPtr = std::shared_ptr<SteeringBehavior>;

// ---------------------------------------------------------------------------
// Funciones de las diapositivas (C03: "Steering Behavior Structure" y "Seek")
// ---------------------------------------------------------------------------

// DesiredVelocity del Seek: hacia el objetivo a MaxSpeed.
Vector2 CalculateSeekVelocity(const Vector2& targetPosition, const Agent& agent);
// SteeringForce = (DesiredVelocity - Velocity) / MaxSpeed * MaxForce.
Vector2 CalculateSteeringForce(const Vector2& desiredVelocity, const Agent& agent);

// ---------------------------------------------------------------------------
// Hojas
// ---------------------------------------------------------------------------

// [Tarea 2/4] Seek: ir hacia agent.target.
class Seek final : public SteeringBehavior
{
public:
    Steering GetSteering(const Agent& agent, const World& world) const override;
};

// [Tarea 2/4] Arrive: como Seek, pero frena dentro de SlowingRadius y llega
// al objetivo con velocidad 0.
class Arrive final : public SteeringBehavior
{
public:
    explicit Arrive(float slowingRadius) : slowingRadius_(slowingRadius) {}
    Steering GetSteering(const Agent& agent, const World& world) const override;
private:
    float slowingRadius_;   // SlowingRadius: radio a partir del cual frena
};

// [Tarea 3] Flocking - Separation: alejarse (Flee) de todos los vecinos a la vez.
// Devuelve separationDirection (vector unitario).
class Separation final : public SteeringBehavior
{
public:
    explicit Separation(float neighborRadius) : neighborRadius_(neighborRadius) {}
    Steering GetSteering(const Agent& agent, const World& world) const override;
private:
    float neighborRadius_;   // NEIGHBOR_RADIUS
};

// [Tarea 3] Flocking - Cohesion: acercarse (Seek) al centro de masa de los vecinos.
// Devuelve cohesionDirection (vector unitario).
class Cohesion final : public SteeringBehavior
{
public:
    explicit Cohesion(float neighborRadius) : neighborRadius_(neighborRadius) {}
    Steering GetSteering(const Agent& agent, const World& world) const override;
private:
    float neighborRadius_;   // NEIGHBOR_RADIUS
};

// [Tarea 3] Flocking - Alignment: direccion de la velocidad media de los vecinos.
// Devuelve alignmentDirection (vector unitario).
class Alignment final : public SteeringBehavior
{
public:
    explicit Alignment(float neighborRadius) : neighborRadius_(neighborRadius) {}
    Steering GetSteering(const Agent& agent, const World& world) const override;
private:
    float neighborRadius_;   // NEIGHBOR_RADIUS
};

// [Tarea 4] Obstacle Avoidance (C02): lanza "ray casts" hacia el objetivo
// (tres: el central y uno desde cada hombro); si alguno choca con un
// obstaculo, hace Seek de un punto situado sobre la normal de la superficie,
// a avoidanceDistance del punto de choque, y desplazado a lo largo de la
// pared para rodearla.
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

// ---------------------------------------------------------------------------
// Composites
// ---------------------------------------------------------------------------

// [Tarea 2] Composite: guarda los hijos (hojas u otros composites) con su peso.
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

// [Tarea 2] Weighted Blending (C03):
//   steeringForce_total = steering1 * weight1 + ... + steeringN * weightN;
// finalFactor multiplica el resultado al final, como el
// "flockingForce *= K_MAX_FLOCKING_FORCE" del Flocking (C02). Por defecto 1.
class WeightedBlending final : public CompositeBehavior
{
public:
    explicit WeightedBlending(float finalFactor = 1.0f) : finalFactor_(finalFactor) {}
    Steering GetSteering(const Agent& agent, const World& world) const override;
private:
    float finalFactor_;
};

// [Tarea 2] Prioritized List = "Prioritized Weighted Sum" (C03): los hijos son
// grupos ordenados por prioridad (el primero anadido = el mas importante).
// Devuelve la fuerza del primer grupo cuya fuerza supere K_PRIORITY_THRESHOLD
// e ignora los grupos de menos prioridad.
class PrioritizedList final : public CompositeBehavior
{
public:
    explicit PrioritizedList(float priorityThreshold) : priorityThreshold_(priorityThreshold) {}
    Steering GetSteering(const Agent& agent, const World& world) const override;
private:
    float priorityThreshold_;   // K_PRIORITY_THRESHOLD
};

#endif // ENGINE_STEERING_BEHAVIORS_HPP