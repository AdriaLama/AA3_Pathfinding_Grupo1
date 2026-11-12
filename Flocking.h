#ifndef ENGINE_FLOCKING_HPP
#define ENGINE_FLOCKING_HPP
#include "SteeringBehaviors.h"

class Agent;

// ARCHIVO: flocking en formacion de batalla construido con la jerarquia de la
// tarea 2 - AA1, tarea 3.
// ENCAJE: World::update da a cada agente sin comportamiento propio el
// ArmySteering de abajo, y Agent cambia entre sus dos comportamientos al
// acercarse al objetivo (ver Agent::selectSteering). Todo aqui es composicion
// de clases de SteeringBehaviors.h, sin matematicas de steering nuevas.
//
// Referente: Total War. Un regimiento se mueve como un bloque compacto: los
// soldados mantienen la misma distancia (Separacion), miran y marchan en la
// misma direccion al mismo ritmo (Alineamiento), los rezagados se reincorporan
// al bloque (Cohesion), y todo el bloque va al punto clicado a paso de marcha
// y frena a la vez al llegar (Seek -> Arrive).
//
// El arbol que monta makeMarch (makeArrival es igual con Arrive en vez de Seek):
//   PrioritizedList
//     1. ObstacleAvoidance                rodear arboles/bloques/muros (tarea 4)
//     2. Separation(overlapRadius)        emergencia: solo cuerpos que se solapan
//     3. WeightedBlending
//          WeightedBlending (flocking)    Separacion + Alineamiento + Cohesion
//          Seek                           el hueco del agente (agent.target)
//
// AMPLIAR: para reajustar el ejercito, cambia los numeros de
// FlockingParams::forTileSize / ArmyParams::forTileSize (Flocking.cpp); los
// radios van en casillas, asi siguen a World::tileSize.

struct FlockingParams
{
    float separationRadius;   // unidades del mundo
    float alignmentRadius;
    float cohesionRadius;
    float separationWeight;
    float alignmentWeight;
    float cohesionWeight;

    static FlockingParams forTileSize(float tileSize);
};

// Separacion + Alineamiento + Cohesion como un WeightedBlending (el flock de la tarea 3).
SteeringPtr makeFlocking(const FlockingParams& params);

struct ArmyParams
{
    FlockingParams flocking;
    float flockWeight;         // peso de todo el flock en la mezcla final
    float goalWeight;          // peso de Seek / Arrive en la mezcla final
    float cruiseSpeedFactor;   // fraccion de agent.maxSpeed a la que marcha el ejercito
    float arrivalSlowRadius;   // Arrive empieza a frenar aqui
    float arrivalStopRadius;   // Arrive quiere velocidad cero dentro de este radio
    float arrivalSwitchRadius; // distancia al objetivo a la que Seek se cambia por Arrive
    float overlapRadius;       // radio de la separacion de emergencia (cuerpos tocandose)
    float overlapEpsilon;      // la emergencia manda cuando su fuerza supera esto (u/s^2)
    float obstacleLookAhead;   // cuanto mira por delante ObstacleAvoidance (tarea 4)

    static ArmyParams forTileSize(float tileSize);
};

// Flock + Seek (marchando hacia el objetivo).
SteeringPtr makeMarch(const ArmyParams& params);
// Flock + Arrive (acercandose al objetivo y parando en el).
SteeringPtr makeArrival(const ArmyParams& params);

// La pareja de comportamientos entre los que cambia un soldado. Una sola
// instancia se comparte entre todo el ejercito (los comportamientos no guardan
// estado por agente).
struct ArmySteering
{
    SteeringPtr march;
    SteeringPtr arrival;
    float       switchRadius = 0.0f;

    static ArmySteering make(float tileSize);
    // Da a `agent` estos comportamientos (sustituye los que tuviera).
    void applyTo(Agent& agent) const;
};

#endif // ENGINE_FLOCKING_HPP