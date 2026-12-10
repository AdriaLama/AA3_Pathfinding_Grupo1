#ifndef ENGINE_PATROL_HPP
#define ENGINE_PATROL_HPP

class World;

// ARCHIVO: patrulla del equipo rojo (AA3, tarea 4).
//
// Cada enemigo (Team::Red) tiene una ruta de patrulla (Agent::patrolRoute, en
// bucle). Cuando ha terminado su camino actual elige el siguiente punto de la
// ruta y calcula con A* el camino hasta el; lo sigue el PathFollowing de su
// arbol de steering (Flocking.h: makePatrolSteering).
// Se llama una vez por frame, antes de World::update.
void updatePatrols(World& world);

#endif // ENGINE_PATROL_HPP