// ARCHIVO: flocking en formacion de batalla (implementacion) - AA1, tarea 3.
// ENCAJE: la estructura y el referente (Total War) estan en Flocking.h.
#include "Flocking.h"
#include "Engine/Agent.hpp"

// [Tarea 3] Parametros del flocking ajustados para que parezca una formacion:
// separacion fuerte (huecos regulares), alineamiento medio, cohesion suave.
FlockingParams FlockingParams::forTileSize(float tile)
{
    FlockingParams p;
    p.separationRadius = tile * 1.0f;   // distancia preferida entre soldados
    p.alignmentRadius = tile * 3.0f;   // de quienes copian la direccion
    p.cohesionRadius = tile * 6.0f;   // grande: el bloque no debe partirse en dos
    p.separationWeight = 1.6f;
    p.alignmentWeight = 0.6f;
    p.cohesionWeight = 0.4f;
    return p;
}

// [Tarea 3] Flocking = WeightedBlending(Separacion, Alineamiento, Cohesion).
SteeringPtr makeFlocking(const FlockingParams& params)
{
    auto flock = std::make_shared<WeightedBlending>();
    flock->Add(std::make_shared<Separation>(params.separationRadius), params.separationWeight);
    flock->Add(std::make_shared<Alignment>(params.alignmentRadius), params.alignmentWeight);
    flock->Add(std::make_shared<Cohesion>(params.cohesionRadius), params.cohesionWeight);
    return flock;
}

ArmyParams ArmyParams::forTileSize(float tile)
{
    ArmyParams p;
    p.flocking = FlockingParams::forTileSize(tile);
    p.flockWeight = 1.0f;
    p.goalWeight = 1.0f;
    p.cruiseSpeedFactor = 0.7f;          // marcha, no carrera
    p.arrivalSlowRadius = tile * 4.0f;
    p.arrivalStopRadius = tile * 0.5f;
    p.arrivalSwitchRadius = tile * 5.0f;
    p.overlapRadius = tile * 0.7f;       // los cuerpos miden 0.5 casillas: reaccionar justo antes de tocarse
    p.overlapEpsilon = 140.0f;
    p.obstacleLookAhead = tile * 1.5f;
    return p;
}

namespace {

    // Esqueleto comun de makeMarch / makeArrival: solo cambia el comportamiento de objetivo.
    // [Tareas 2-4] Arbol del ejercito:
    //   PrioritizedList( Obstaculos, Separacion de emergencia,
    //                    WeightedBlending(Flocking, Seek o Arrive) )
    SteeringPtr makeArmyBehaviour(const ArmyParams& params, SteeringPtr goal)
    {
        auto blend = std::make_shared<WeightedBlending>();
        blend->Add(makeFlocking(params.flocking), params.flockWeight);
        blend->Add(std::move(goal), params.goalWeight);

        auto root = std::make_shared<PrioritizedList>(params.overlapEpsilon);
        root->Add(std::make_shared<ObstacleAvoidance>(params.obstacleLookAhead));   // maxima prioridad
        root->Add(std::make_shared<Separation>(params.overlapRadius));
        root->Add(blend);
        return root;
    }

} // namespace

// [Tarea 4] Lejos del objetivo: flocking + Seek.
SteeringPtr makeMarch(const ArmyParams& params)
{
    return makeArmyBehaviour(params, std::make_shared<Seek>(params.cruiseSpeedFactor));
}

// [Tarea 4] Cerca del objetivo: flocking + Arrive.
SteeringPtr makeArrival(const ArmyParams& armyParams)
{
    // Al llegar, cada agente va a su propio hueco de la formacion, asi que la
    // cohesion solo apretaria el bloque y lo haria vibrar: se desactiva.
    ArmyParams params = armyParams;
    params.flocking.cohesionWeight = 0.0f;
    return makeArmyBehaviour(params, std::make_shared<Arrive>(params.arrivalSlowRadius,
        params.arrivalStopRadius,
        params.cruiseSpeedFactor));
}

ArmySteering ArmySteering::make(float tileSize)
{
    ArmyParams params = ArmyParams::forTileSize(tileSize);
    ArmySteering s;
    s.march = makeMarch(params);
    s.arrival = makeArrival(params);
    s.switchRadius = params.arrivalSwitchRadius;
    return s;
}

// [Tarea 2] Cada agente recibe los dos arboles; Agent::selectSteering elige uno u otro.
void ArmySteering::applyTo(Agent& agent) const
{
    agent.steering = march;
    agent.arrivalSteering = arrival;
    agent.arrivalRadius = switchRadius;
}
