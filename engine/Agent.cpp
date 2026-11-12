// FILE: Agent's movement (kinematics) + steering-behaviour plumbing (implementation).
// FITS IN: World::update calls selectSteering/computeSteering/integrate every
// frame; WHAT the agent wants comes from its SteeringBehavior (see
// SteeringBehaviors.hpp / Flocking.hpp), this file only applies it.
// EXTEND: new movement belongs in a SteeringBehavior, not here.
#include "Agent.hpp"
#include "World.hpp"
#include <algorithm>
#include <cmath>

namespace {

    // Summary: whether a body of `radius`, centred at `center`, is clear of
    // blocked tiles. Inputs: world (read-only), center/radius in world units.
    // Output: bool; no side effects. Errors: none.
    // Se comprueban 8 puntos del borde del cuerpo (4 ejes + 4 diagonales).
    // Con solo los 4 de los ejes, un agente podia meterse en la esquina de una
    // casilla bloqueada y quedarse encajado sin poder moverse.
    bool canOccupy(const World& world, const Vector2& center, float radius)
    {
        float d = radius * 0.7071f;
        const Vector2 offsets[8] = {
            Vector2(radius, 0.0f), Vector2(-radius, 0.0f),
            Vector2(0.0f, radius), Vector2(0.0f, -radius),
            Vector2(d, d), Vector2(d, -d), Vector2(-d, d), Vector2(-d, -d),
        };
        for (const Vector2& off : offsets) {
            Vector2 p = center + off;
            int tx, ty;
            world.worldToTile(p, tx, ty);
            if (!world.isWalkable(tx, ty)) {
                return false;
            }
        }
        return true;
    }


    // Por debajo de esta velocidad Y de esta fraccion de maxForce el agente esta
    // "quieto": se pone su velocidad a cero, asi un grupo que ha llegado a su
    // destino se queda parado en vez de temblar por pequenas fuerzas opuestas
    // de separacion/cohesion.
    const float kRestSpeed = 6.0f;
    const float kRestForceFraction = 0.05f;

} // namespace

// [Tarea 2] Cambio dinamico de comportamiento: Seek -> Arrive al acercarse al
// objetivo, y vuelta a Seek si se aleja (con margen para que no parpadee).
void Agent::selectSteering()
{
    if (!arrivalSteering || arrivalRadius <= 0.0f || !hasTarget) {
        arriving_ = false;
        return;
    }
    float dist = distance(position, target);
    if (arriving_) {
        if (dist > arrivalRadius * 1.25f) {
            arriving_ = false;
        }
    }
    else if (dist < arrivalRadius) {
        arriving_ = true;
    }
}

Vector2 Agent::computeSteering(const World& world) const
{
    const SteeringPtr& active = arriving_ ? arrivalSteering : steering;
    if (!active) {
        return Vector2(0.0f, 0.0f);
    }
    return active->GetSteering(*this, world).linear;
}

void Agent::integrate(float dt, const World& world, const Vector2& force)
{
    // Update Loop (C01/C03):
    //   Acceleration = SteeringForce / Mass;
    //   Velocity = Velocity + Acceleration * deltaTime;
    //   Velocity = Truncate(Velocity, Max_Speed);
    //   Position = Position + Velocity * deltaTime;   (mas abajo, con colision)
    Vector2 acceleration = force / mass;
    velocity = velocity + acceleration * dt;
    velocity = velocity.truncated(maxSpeed);

    if (velocity.lengthSquared() < kRestSpeed * kRestSpeed &&
        acceleration.lengthSquared() < (kRestForceFraction * maxForce) * (kRestForceFraction * maxForce)) {
        velocity = Vector2(0.0f, 0.0f);
        return;
    }

    // Position = Position + Velocity * deltaTime, un eje cada vez (parte del
    // framework): asi el agente se desliza por el borde de una casilla bloqueada
    // en vez de pararse en seco; el eje bloqueado pierde su velocidad.
    Vector2 delta = velocity * dt;
    Vector2 candidate = position;
    candidate.x += delta.x;
    if (canOccupy(world, candidate, radius)) position.x = candidate.x;
    else velocity.x = 0.0f;
    candidate = position;
    candidate.y += delta.y;
    if (canOccupy(world, candidate, radius)) position.y = candidate.y;
    else velocity.y = 0.0f;
    if (velocity.lengthSquared() > 1e-4f) heading = std::atan2(velocity.y, velocity.x);
}

void Agent::update(float dt, const World& world)
{
    selectSteering();
    integrate(dt, world, computeSteering(world));
}

// See Agent.hpp for the full contract (initInfluence/setInfluence/influenceAt/
// clearInfluence) - implementation notes only below.

void Agent::initInfluence(const World& world)
{
    influenceWidth_ = world.widthTiles;
    influenceHeight_ = world.heightTiles;
    influence_.assign((size_t)influenceWidth_ * influenceHeight_, 0.0f);
}

void Agent::setInfluence(int tileX, int tileY, float value)
{
    if (tileX < 0 || tileY < 0 || tileX >= influenceWidth_ || tileY >= influenceHeight_) {
        return;
    }
    influence_[(size_t)tileY * influenceWidth_ + tileX] = value;
}

float Agent::influenceAt(int tileX, int tileY) const
{
    if (tileX < 0 || tileY < 0 || tileX >= influenceWidth_ || tileY >= influenceHeight_) {
        return 0.0f;
    }
    return influence_[(size_t)tileY * influenceWidth_ + tileX];
}

void Agent::clearInfluence()
{
    std::fill(influence_.begin(), influence_.end(), 0.0f);
}