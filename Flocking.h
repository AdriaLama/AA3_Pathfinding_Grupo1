#ifndef ENGINE_FLOCKING_HPP
#define ENGINE_FLOCKING_HPP
#include "SteeringBehaviors.h"

class Agent;

// ARCHIVO: el arbol de steering behaviors del ejercito (tareas 3 y 4).
//
// Referente: Total War. Un regimiento se mueve como un bloque: los soldados
// mantienen la distancia (Separation), van juntos hacia el centro del grupo
// (Cohesion), marchan en la misma direccion (Alignment) y todo el bloque va
// al punto clicado y frena al llegar (Seek -> Arrive).
//
// Arbol (Prioritized Weighted Sum de la diapositiva C03, por grupos):
//   PrioritizedList
//     Grupo 1: ObstacleAvoidance                         (esquivar obstaculos)
//     Grupo 2: Separation de emergencia                  (cuerpos tocandose)
//     Grupo 3: Flocking + Seek (o Arrive al llegar)      (movimiento normal)
//
// Flocking = WeightedBlending(Separation, Cohesion, Alignment) * K_MAX_FLOCKING_FORCE

// [Tarea 3] Flocking como composite de Separation, Cohesion y Alignment.
// withCohesion = false al llegar: cada soldado va a su hueco y la cohesion
// solo apretaria el bloque.
SteeringPtr makeFlocking(float tileSize, bool withCohesion);

// [AA3 T4] Arbol de steering de los enemigos que patrullan (equipo rojo):
//   PrioritizedList( ObstacleAvoidance, Separation de emergencia, PathFollowing ).
// Siguen el camino de A* hasta cada punto de su ruta de patrulla; sin flocking.
SteeringPtr makePatrolSteering(float tileSize);

// [Tarea 2] Los dos arboles de un soldado: march (con Seek) para cuando esta
// lejos del objetivo y arrival (con Arrive) para cuando esta cerca.
// Se comparten entre todo el ejercito.
struct ArmySteering
{
    SteeringPtr march;
    SteeringPtr arrival;
    float       switchRadius = 0.0f;   // distancia a la que se pasa de Seek a Arrive

    static ArmySteering make(float tileSize);
    void applyTo(Agent& agent) const;
};

#endif // ENGINE_FLOCKING_HPP