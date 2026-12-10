#pragma once
#ifndef ENGINE_PATHFINDING_HPP
#define ENGINE_PATHFINDING_HPP
#include <vector>
#include <memory>
#include <functional>

class World;

// ARCHIVO: pathfinding sobre la graella de casillas del World (AA3, tarea 1).
//
// Cuatro algoritmos (BFS, Dijkstra, Greedy Best-First, A*) con la MISMA interfaz:
// findPath() devuelve camino, coste, nodos explorados y tiempo de calculo.
//
// Reglas de la graella:
//   - 8 vecinos. Coste 1 en recto y sqrt(2) en diagonal.
//   - Sin cortar esquinas: una diagonal solo vale si las dos casillas
//     ortogonales adyacentes tambien son caminables.
//   - Heuristica octil (admisible y consistente con costes 1 y sqrt(2)).
//
// Preparado para la tarea 4: PathOptions::extraCost permite sumar un coste por
// casilla (p.ej. w * influencia). El coste de entrar en una casilla es
// (1 + extraCost) * longitudDelMovimiento. Con extraCost vacio = tarea 1.

enum class PathAlgorithm { BFS, Dijkstra, Greedy, AStar };

const char* algorithmName(PathAlgorithm a);
PathAlgorithm nextAlgorithm(PathAlgorithm a);   // BFS -> Dijkstra -> Greedy -> A* -> BFS

struct TileCoord
{
    int x = 0;
    int y = 0;
    TileCoord() = default;
    TileCoord(int x, int y) : x(x), y(y) {}
    bool operator==(const TileCoord& o) const { return x == o.x && y == o.y; }
    bool operator!=(const TileCoord& o) const { return !(*this == o); }
};

// Coste extra (>= 0) de entrar en la casilla (x, y). Vacio = sin coste extra.
using TileCostFn = std::function<float(int x, int y)>;

struct PathOptions
{
    // Guarda el orden en el que se expanden los nodos (para pintarlo en el mapa
    // de influencia). Desactivado por defecto para no ensuciar el cronometro.
    bool recordExploration = false;
    TileCostFn extraCost;
};

struct PathResult
{
    bool found = false;
    std::vector<TileCoord> path;              // origen ... destino (ambos incluidos)
    float cost = 0.0f;       // suma de costes de los pasos del camino
    int nodesExplored = 0; // nodos expandidos (sacados de la frontera)
    double timeUs = 0.0;      // microsegundos de calculo (incluye reservar memoria)
    std::vector<TileCoord> explorationOrder;  // solo si recordExploration
};

class PathfindingAlgorithm
{
public:
    virtual ~PathfindingAlgorithm() = default;

    virtual PathAlgorithm id() const = 0;
    const char* name() const { return algorithmName(id()); }

    // Interfaz comun a los cuatro algoritmos.
    PathResult findPath(const World& world, TileCoord start, TileCoord goal,
        const PathOptions& options = PathOptions()) const;

protected:
    // Politica de cada algoritmo; el bucle de busqueda es comun.
    virtual bool  usesFifo() const { return false; }       // BFS: cola FIFO
    virtual bool  reopensNodes() const { return false; }   // Dijkstra/A*: mejoran g
    virtual float priority(float g, float h) const = 0;    // menor sale antes
};

std::unique_ptr<PathfindingAlgorithm> makePathfinder(PathAlgorithm a);

// Atajo: crea el algoritmo, busca y devuelve el resultado.
PathResult findPath(const World& world, PathAlgorithm algo, TileCoord start, TileCoord goal,
    const PathOptions& options = PathOptions());

#endif // ENGINE_PATHFINDING_HPP