// FILE: World's tile-grid queries + agent-list simulation step (implementation).
// FITS IN: see World.hpp for the full per-method contracts; this file is the
// "how", not the "what/why". EXTEND: World.hpp's header explains where to
// add another shared per-tile layer.
#include "World.hpp"

World::World(int widthTiles, int heightTiles, int tileSize)
    : widthTiles(widthTiles), heightTiles(heightTiles), tileSize(tileSize)
{
    if (widthTiles > 0 && heightTiles > 0) {
        blocked_.assign((size_t)widthTiles * heightTiles, 0);
    }
}

bool World::inBounds(int tileX, int tileY) const
{
    return tileX >= 0 && tileY >= 0 && tileX < widthTiles && tileY < heightTiles;
}

bool World::isWalkable(int tileX, int tileY) const
{
    if (!inBounds(tileX, tileY)) {
        return false;
    }
    return blocked_[index(tileX, tileY)] == 0;
}

void World::setBlocked(int tileX, int tileY, bool blocked)
{
    if (!inBounds(tileX, tileY)) {
        return;
    }
    blocked_[index(tileX, tileY)] = blocked ? 1 : 0;
}

Vector2 World::tileCenter(int tileX, int tileY) const
{
    return Vector2((tileX + 0.5f) * tileSize, (tileY + 0.5f) * tileSize);
}

void World::worldToTile(const Vector2& p, int& tileX, int& tileY) const
{
    // WATCH OUT: (int) truncates toward zero, not floor - see World.hpp.
    tileX = (tileSize > 0) ? (int)(p.x / tileSize) : 0;
    tileY = (tileSize > 0) ? (int)(p.y / tileSize) : 0;
}

void World::addObject(ObjectType type, int tileX, int tileY, int tileIndex)
{
    if (!inBounds(tileX, tileY)) {
        return;
    }
    WorldObject obj;
    obj.type = type;
    obj.tileX = tileX;
    obj.tileY = tileY;
    obj.position = tileCenter(tileX, tileY);
    obj.tileIndex = tileIndex;
    objects.push_back(obj);
    setBlocked(tileX, tileY, true);
}

void World::update(float dt)
{
    // [Tarea 3] Todos los soldados comparten el mismo arbol de comportamientos.
    // Los agentes sin comportamiento propio reciben el del ejercito. Se crea una
    // vez, la primera vez que se usa, para coger el tileSize con el que se cargo el mapa.
    if (!armyReady_ && tileSize > 0) {
        armySteering_ = ArmySteering::make((float)tileSize);
        armyReady_ = true;
    }
    if (armyReady_) {
        for (Agent& agent : agents) {
            if (!agent.steering) {
                armySteering_.applyTo(agent);
            }
        }
    }

    // [Tarea 4] Interaccion con otros agentes.
    // Reclutamiento: un neutral se une si un reclutado esta a menos de 1.5 tiles.
    // Se recoge primero y se aplica despues, para que no haya reclutamiento en
    // cadena dentro del mismo frame.
    const float recruitRadius = tileSize * 1.5f;
    std::vector<size_t> toRecruit;
    for (size_t n = 0; n < agents.size(); ++n) {
        if (agents[n].recruited) continue;
        for (const Agent& a : agents) {
            if (a.recruited && a.team == Team::Blue && distance(a.position, agents[n].position) < recruitRadius) {   // [AA3 T4] solo el azul recluta
                toRecruit.push_back(n);
                break;
            }
        }
    }
    for (size_t n : toRecruit) {
        // Hereda el destino actual del ejercito para que se ponga en marcha.
        for (const Agent& a : agents) {
            if (a.recruited && a.team == Team::Blue && distance(a.position, agents[n].position) < recruitRadius) {   // [AA3 T4] solo el azul recluta
                agents[n].target = a.target;
                agents[n].hasTarget = a.hasTarget;
                agents[n].path = a.path;              // [AA3 T3] tambien hereda el camino
                agents[n].pathIndex = a.pathIndex;
                break;
            }
        }
        agents[n].recruited = true;
    }

    // Pasada 1: todos deciden con la misma foto del mundo. Pasada 2: todos se mueven.
    forces_.assign(agents.size(), Vector2(0.0f, 0.0f));
    for (size_t i = 0; i < agents.size(); ++i) {
        if (!agents[i].recruited) continue;
        agents[i].selectSteering();
        forces_[i] = agents[i].computeSteering(*this);
    }
    for (size_t i = 0; i < agents.size(); ++i) {
        if (!agents[i].recruited) continue;
        agents[i].integrate(dt, *this, forces_[i]);
    }
}