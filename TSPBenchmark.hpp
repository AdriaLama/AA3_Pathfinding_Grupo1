#ifndef ENGINE_TSPBENCHMARK_HPP
#define ENGINE_TSPBENCHMARK_HPP
#include <string>

class World;

// ARCHIVO: benchmark del viajante en funcion de K (AA3, tarea 2).
//
// Para K = 1, 2, 3, ... (hasta kTspMaxBruteForceK) y varias instancias por K:
//   - genera origen, destino y K banderas aleatorias (semilla fija; las
//     banderas de K son las primeras K de la misma lista, asi los K son
//     comparables entre si). Todos los puntos son alcanzables.
//   - mide el tiempo de la matriz de distancias (A*), de la fuerza bruta y del
//     vecino mas cercano (media de varias ejecuciones cuando son muy rapidos).
//   - compara el coste del vecino mas cercano con el optimo (fuerza bruta).
// Se detiene cuando la fuerza bruta de la K siguiente se estima en mas de ~2 s
// (para no colgar el juego); esas K aparecen como "no medida".
//
// Indica la primera K en la que la fuerza bruta supera los 16 ms (un frame a
// 60 FPS). Escribe la tabla en logs/tsp_<mapName>.md y la devuelve.
//
// Se ejecuta de forma bloqueante: el juego se queda quieto unos segundos.
std::string runTspScalingBenchmark(const World& world, const std::string& mapName,
    int instances = 5, unsigned seed = 2024);

#endif // ENGINE_TSPBENCHMARK_HPP