#ifndef ENGINE_AGENT_HPP
#define ENGINE_AGENT_HPP
#include <vector>
#include "Vector2.hpp"
#include "SteeringBehaviors.h"

class World; // forward declaration (Agent.cpp includes World.hpp)

// [AA3 T4] Equipo del agente. Azul = el ejercito del jugador; rojo = los
// enemigos que patrullan. El flocking, el reclutamiento y la formacion solo
// cuentan agentes del mismo equipo.
enum class Team { Blue, Red };

// FILE: a moving agent - the thing students' AI actually drives.
// FITS IN: pure kinematics/AI, no SDL/rendering/isometric maths (Game draws it).
// The agent no longer decides how to move by itself: it holds a steering
// behaviour (SteeringBehaviors.hpp) and just integrates whatever acceleration
// that behaviour asks for. Swap `steering` at any time to change how it moves.
// EXTEND: new movement = a new SteeringBehavior (or a composite of existing
// ones) assigned to `steering`; Agent itself should not need to change.
class Agent
{
public:
    Vector2 position;                 // world-space position
    Vector2 velocity;                 // world-space velocity (units / second)
    // Constantes del agente (diapositivas C01/C03): Max_Speed, Max_Force y Mass.
    // Ajustadas a World::tileSize (64 unidades por casilla).
    float   maxSpeed = 280.0f;        // Max_Speed: velocidad de marcha (unidades / segundo)
    float   maxForce = 1120.0f;       // Max_Force (unidades / segundo^2)
    float   mass = 1.0f;              // Mass
    float   radius = 16.0f;         // body radius, for later collision / arrival
    float   heading = 0.0f;          // facing angle in radians (derived from velocity)

    // false = soldado neutral esperando a ser reclutado: no se mueve y el
    // ejercito lo ignora hasta que World::update lo marca como reclutado.
    bool    recruited = true;

    // [AA3 T4] Equipo y, para el rojo, su ruta de patrulla (centros de casilla en
    // coordenadas del mundo, se recorren en bucle). patrolIndex = el punto al que va.
    Team                 team = Team::Blue;
    std::vector<Vector2> patrolRoute;
    size_t               patrolIndex = 0;

    // Objetivo actual en coordenadas del mundo, y si hay uno. Cada agente tiene
    // el suyo (no compartido), asi Game puede mandar a cada soldado a su hueco
    // de la formacion (ver Game::updateMouseTarget). Lo leen Seek y Arrive.
    Vector2 target;
    bool    hasTarget = false;

    // --- Steering behaviors (tarea 2) -------------------------------------
    // El comportamiento que mueve a este agente. Si se deja en null,
    // World::update le da el comportamiento compartido del ejercito
    // (Flocking.h). No guardan estado por agente, asi que el mismo objeto se
    // puede compartir entre muchos agentes.
    SteeringPtr steering;
    // Cambio dinamico opcional: mientras el agente esta a menos de arrivalRadius
    // de su objetivo, se usa arrivalSteering en vez de `steering` (Seek ->
    // Arrive cuando el ejercito se acerca al puntero). Sin poner / radio <= 0 = nunca.
    SteeringPtr arrivalSteering;
    float       arrivalRadius = 0.0f;

    // --- Seguimiento de camino (AA3, tarea 3) ------------------------------
    // Lista de waypoints (coordenadas del mundo) que sigue PathFollowing. Los
    // comportamientos no guardan estado y se comparten entre soldados, asi que
    // el camino y el progreso por el viven aqui, en cada agente.
    // Mientras quedan waypoints, el objetivo "de verdad" es el waypoint actual
    // (currentGoal) y no `target`; al acabar el camino se vuelve a `target`
    // (el hueco de la formacion), con el Seek -> Arrive de siempre.
    std::vector<Vector2> path;
    size_t               pathIndex = 0;          // waypoint que se persigue ahora
    float                pathReachRadius = 48.0f; // se da por alcanzado a menos de esto (unidades; 64 = 1 casilla)
    bool    followingPath() const { return pathIndex < path.size(); }
    Vector2 currentGoal() const { return followingPath() ? path[pathIndex] : target; }
    void    setPath(const std::vector<Vector2>& waypoints);   // empieza por el primero
    void    clearPath();

    // Decide que comportamiento esta activo este frame (steering o
    // arrivalSteering). Con histeresis: pasa a arrival en arrivalRadius pero solo
    // vuelve a 1.25 * arrivalRadius, asi un agente justo en el borde no parpadea
    // entre los dos. Efecto: actualiza el flag privado.
    void selectSteering();
    // SteeringForce = CalculateSteeringForce(...): la fuerza que pide el
    // comportamiento activo. Sin comportamiento devuelve (0,0).
    Vector2 computeSteering(const World& world) const;
    // Update Loop de las diapositivas: aplica `force` durante dt segundos
    // (aceleracion, velocidad, posicion con colision contra casillas y
    // orientacion). Solo modifica este agente.
    // CUIDADO: los demas agentes solo se leen en computeSteering, asi que hay
    // que llamar a computeSteering para TODOS primero e integrar despues (como
    // hace World::update); si no, ven vecinos a medio actualizar.
    void integrate(float dt, const World& world, const Vector2& force);
    // Summary: convenience for a single agent: selectSteering + computeSteering
    // + integrate. World::update does NOT use this (it needs two passes).
    void update(float dt, const World& world);

    // --- Influence map (per-agent scalar field over the tile grid) --------
    // Summary: a per-agent per-tile float layer for AI code to read/write:
    // influence, a cost field, a visited-heatmap, whatever an exercise needs.
    // IMPORTANT INVARIANT: call initInfluence() once (sized to World's tile
    // grid) before set/at - skip it and the map silently stays 0x0, so
    // setInfluence/influenceAt just no-op/return 0 instead of crashing.
    // EXTEND: add more layers the same way (another vector + width/height)
    // if an exercise needs, say, a cost field alongside a visited-heatmap.
    void  initInfluence(const World& world);
    void  setInfluence(int tileX, int tileY, float value);
    float influenceAt(int tileX, int tileY) const;   // 0 if out of bounds or uninitialised
    void  clearInfluence();

private:
    bool               arriving_ = false;   // true mientras arrivalSteering es el activo

    int                influenceWidth_ = 0;
    int                influenceHeight_ = 0;
    std::vector<float> influence_;
};

#endif // ENGINE_AGENT_HPP