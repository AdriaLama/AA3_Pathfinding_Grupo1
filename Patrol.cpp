// ARCHIVO: implementacion de Patrol.hpp.
#include "Patrol.hpp"
#include "Pathfinding.hpp"
#if __has_include("World.hpp")
#include "World.hpp"
#elif __has_include("Engine/World.hpp")
#include "Engine/World.hpp"
#else
#include "../engine/World.hpp"
#endif
#include <vector>

void updatePatrols(World& world)
{
    for (Agent& a : world.agents) {
        if (a.team != Team::Red || a.patrolRoute.empty() || a.followingPath()) {
            continue;   // no es enemigo, no patrulla, o aun esta en camino
        }
        // Sin camino pendiente: ha llegado a su punto (o es la primera vez) -> el siguiente.
        a.patrolIndex = (a.patrolIndex + 1) % a.patrolRoute.size();
        a.target = a.patrolRoute[a.patrolIndex];
        a.hasTarget = true;

        int ax, ay, tx, ty;
        world.worldToTile(a.position, ax, ay);
        world.worldToTile(a.target, tx, ty);
        PathResult r = findPath(world, PathAlgorithm::AStar, TileCoord(ax, ay), TileCoord(tx, ty));
        if (!r.found) {
            continue;   // punto inalcanzable: se prueba con el siguiente en el proximo frame
        }
        std::vector<Vector2> waypoints;
        waypoints.reserve(r.path.size());
        for (const TileCoord& t : r.path) {
            waypoints.push_back(world.tileCenter(t.x, t.y));
        }
        a.setPath(waypoints);
    }
}