#include "Flocking.h"
#include "Engine/Agent.hpp"

// K_SEPARATION_FORCE > K_COHESION_FORCE > K_ALIGNMENT_FORCE
const float K_SEPARATION_FORCE = 2.0f;
const float K_COHESION_FORCE = 0.6f;
const float K_ALIGNMENT_FORCE = 0.4f;
// flockingForce *= K_MAX_FLOCKING_FORCE (unidades / segundo^2)
const float K_MAX_FLOCKING_FORCE = 500.0f;

// NEIGHBOR_RADIUS de cada regla, en casillas
const float SEPARATION_RADIUS = 0.7f;   // menor que el hueco de la formacion (1 casilla)
const float COHESION_RADIUS = 6.0f;     // grande: el bloque no se parte
const float ALIGNMENT_RADIUS = 3.0f;

//Fuerza minima para que un grupo de la PrioritizedList mande
const float K_PRIORITY_THRESHOLD = 50.0f;

// Separacion de emergencia: cuando dos cuerpos casi se tocan
const float EMERGENCY_RADIUS = 0.6f;               // casillas (los cuerpos miden 0.5)
const float K_EMERGENCY_SEPARATION_FORCE = 1000.0f;

//Obstacle Avoidance
const float AVOIDANCE_LOOKAHEAD = 1.5f;   // casillas: largo del ray cast
const float AVOIDANCE_DISTANCE = 1.0f;    // casillas: avoidTarget sobre la normal

// Arrive
const float SLOWING_RADIUS = 4.0f;        // casillas: empieza a frenar
const float ARRIVE_SWITCH_RADIUS = 5.0f;  // casillas: se cambia Seek por Arrive


SteeringPtr makeFlocking(float tile, bool withCohesion)
{
    // flockingForce = separationDirection * K_SEPARATION_FORCE
    //               + cohesionDirection   * K_COHESION_FORCE
    //               + alignmentDirection  * K_ALIGNMENT_FORCE;
    // flockingForce *= K_MAX_FLOCKING_FORCE;
    auto flocking = std::make_shared<WeightedBlending>(K_MAX_FLOCKING_FORCE);
    flocking->Add(std::make_shared<Separation>(SEPARATION_RADIUS * tile), K_SEPARATION_FORCE);
    if (withCohesion)
        flocking->Add(std::make_shared<Cohesion>(COHESION_RADIUS * tile), K_COHESION_FORCE);
    flocking->Add(std::make_shared<Alignment>(ALIGNMENT_RADIUS * tile), K_ALIGNMENT_FORCE);
    return flocking;
}

namespace {

    //Monta el arbol completo. Solo cambia el comportamiento de
    // objetivo (Seek o Arrive) y si el flocking lleva cohesion.
    SteeringPtr makeArmyBehaviour(float tile, SteeringPtr goal, bool withCohesion)
    {
        // Grupo 1: esquivar obstaculos
        auto avoidGroup = std::make_shared<WeightedBlending>();
        avoidGroup->Add(std::make_shared<ObstacleAvoidance>(AVOIDANCE_LOOKAHEAD * tile,
            AVOIDANCE_DISTANCE * tile));

        // Grupo 2: separacion de emergencia
        auto emergencyGroup = std::make_shared<WeightedBlending>();
        emergencyGroup->Add(std::make_shared<Separation>(EMERGENCY_RADIUS * tile),
            K_EMERGENCY_SEPARATION_FORCE);

        // Grupo 3: movimiento normal = flocking + Seek/Arrive
        auto moveGroup = std::make_shared<WeightedBlending>();
        moveGroup->Add(makeFlocking(tile, withCohesion));
        moveGroup->Add(goal);

        // Prioritized Weighted Sum: manda el primer grupo con fuerza significativa
        auto root = std::make_shared<PrioritizedList>(K_PRIORITY_THRESHOLD);
        root->Add(avoidGroup);
        root->Add(emergencyGroup);
        root->Add(moveGroup);
        return root;
    }

}

// [AA3 T4] Patrulla del equipo rojo: esquivar obstaculos > separacion de emergencia > seguir el camino.
SteeringPtr makePatrolSteering(float tile)
{
    auto avoidGroup = std::make_shared<WeightedBlending>();
    avoidGroup->Add(std::make_shared<ObstacleAvoidance>(AVOIDANCE_LOOKAHEAD * tile,
        AVOIDANCE_DISTANCE * tile));

    auto emergencyGroup = std::make_shared<WeightedBlending>();
    emergencyGroup->Add(std::make_shared<Separation>(EMERGENCY_RADIUS * tile),
        K_EMERGENCY_SEPARATION_FORCE);

    auto moveGroup = std::make_shared<WeightedBlending>();
    moveGroup->Add(std::make_shared<PathFollowing>());

    auto root = std::make_shared<PrioritizedList>(K_PRIORITY_THRESHOLD);
    root->Add(avoidGroup);
    root->Add(emergencyGroup);
    root->Add(moveGroup);
    return root;
}

ArmySteering ArmySteering::make(float tile)
{
    ArmySteering s;
    // [AA3 T3] marcha = flocking + PathFollowing (antes Seek). Sin camino, PathFollowing
    // hace Seek a agent.target, asi que el comportamiento de la AA1 se conserva.
    s.march = makeArmyBehaviour(tile, std::make_shared<PathFollowing>(), true);
    s.arrival = makeArmyBehaviour(tile, std::make_shared<Arrive>(SLOWING_RADIUS * tile), false);
    s.switchRadius = ARRIVE_SWITCH_RADIUS * tile;
    return s;
}

//Cada soldado recibe los dos arboles; Agent::selectSteering elige uno u otro.
void ArmySteering::applyTo(Agent& agent) const
{
    agent.steering = march;
    agent.arrivalSteering = arrival;
    agent.arrivalRadius = switchRadius;
}