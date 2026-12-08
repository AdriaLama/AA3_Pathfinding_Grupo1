#pragma once
#ifndef ENGINE_TSP_HPP
#define ENGINE_TSP_HPP
#include <vector>
#include "Pathfinding.hpp"

class World;

// ARCHIVO: viajante (TSP) sobre banderas (AA3, tarea 2).
//
// El ejercito sale de `start`, pasa por las K banderas y termina en `goal`
// (el punto clicado). Origen y destino estan fijados: solo se decide el ORDEN
// de las banderas.
//
// Indices de la matriz de distancias (K + 2 puntos):
//     0        = origen
//     1 .. K   = banderas
//     K + 1    = objetivo final
// En TspResult::order las banderas se numeran de 0 a K-1 (sin el desplazamiento).
//
// Las distancias salen de A* (costes reales sobre la graella, con rodeos).

// Limite de seguridad de la fuerza bruta: 12! = 479 millones de permutaciones
// colgarian el juego. Por encima de este K, solveBruteForce rechaza el problema.
const int kTspMaxBruteForceK = 12;

struct TspProblem
{
    TileCoord              start;
    std::vector<TileCoord> flags;
    TileCoord              goal;
    int K() const { return (int)flags.size(); }
};

struct DistanceMatrix
{
    int                n = 0;               // K + 2
    std::vector<float> d;                   // n * n, coste de A* (infinito si no hay camino)
    double             timeUs = 0.0;        // tiempo de calcular la matriz (A* x pares)
    bool               allReachable = true; // false si algun par necesario no tiene camino
    int                searches = 0;        // busquedas A* realizadas

    float at(int i, int j) const { return d[(size_t)i * n + j]; }
};

// Calcula solo los pares necesarios (el coste es simetrico, asi que la mitad)
// y no hace falta origen<->destino salvo cuando K = 0.
DistanceMatrix buildDistanceMatrix(const World& world, const TspProblem& problem);

struct TspResult
{
    bool             valid = false;
    std::vector<int> order;          // banderas (0..K-1) en orden de visita
    float            cost = 0.0f;    // origen -> banderas -> destino
    double           timeUs = 0.0;   // tiempo de RESOLVER (sin la matriz)
    long long        evaluated = 0;  // rutas completas evaluadas (K! en fuerza bruta)
};

// Optimo: prueba todas las permutaciones (sin podas, para medir la fuerza bruta real).
TspResult solveBruteForce(const DistanceMatrix& matrix, int K);

// Aproximado: desde el origen, ir siempre a la bandera libre mas cercana.
TspResult solveNearestNeighbour(const DistanceMatrix& matrix, int K);

// Camino completo (en casillas) origen -> banderas en `order` -> destino, uniendo
// tramos de A*. Vacio si algun tramo no tiene camino. `costOut` = coste total.
std::vector<TileCoord> buildTourPath(const World& world, const TspProblem& problem,
    const std::vector<int>& order, float* costOut = nullptr);

#endif // ENGINE_TSP_HPP