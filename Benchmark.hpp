#pragma once
#ifndef ENGINE_BENCHMARK_HPP
#define ENGINE_BENCHMARK_HPP
#include <string>

class World;

// ARCHIVO: benchmark de pathfinding (AA3, tarea 1).
//
// Sobre el mapa cargado en `world`:
//   1. Genera `numPairs` parejas origen/destino aleatorias (semilla fija, asi
//      son las mismas en cada ejecucion): ambas casillas caminables, separadas
//      al menos `minDistance` casillas (octil) y con camino entre ellas.
//   2. Ejecuta BFS, Dijkstra, Greedy y A* sobre LAS MISMAS parejas, sin
//      registrar la exploracion (para no contaminar el cronometro).
//   3. Calcula min / max / media de nodos explorados, tiempo (us) y coste.
//      El tiempo de cada pareja es la media de `repetitions` ejecuciones
//      (tras una de calentamiento) para reducir el ruido del reloj.
//
// Escribe la tabla en Markdown en logs/benchmark_<mapName>.md y la devuelve.
std::string runPathfindingBenchmark(const World& world, const std::string& mapName,
    int numPairs = 20, unsigned seed = 2024,
    int repetitions = 20, int minDistance = 20);

#endif // ENGINE_BENCHMARK_HPP