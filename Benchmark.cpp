// ARCHIVO: implementacion de Benchmark.hpp.
#include "Benchmark.hpp"
#include "Pathfinding.hpp"
#if __has_include("World.hpp")
#include "World.hpp"
#elif __has_include("Engine/World.hpp")
#include "Engine/World.hpp"
#else
#include "../engine/World.hpp"
#endif
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <random>
#include <sstream>
#include <utility>
#include <vector>

namespace {

    const PathAlgorithm kAlgos[4] = {
        PathAlgorithm::BFS, PathAlgorithm::Dijkstra, PathAlgorithm::Greedy, PathAlgorithm::AStar
    };
    const int kDijkstra = 1;   // indice en kAlgos: referencia de coste optimo

    struct Stat
    {
        double mn = 1e30;
        double mx = -1e30;
        double sum = 0.0;
        int    n = 0;
        void   add(double v) { mn = std::min(mn, v); mx = std::max(mx, v); sum += v; ++n; }
        double avg() const { return n > 0 ? sum / n : 0.0; }
    };

    struct AlgoStats
    {
        Stat nodes, time, cost;
        std::vector<float> costs;    // coste por pareja (para comparar con el optimo)
        int    suboptimal = 0;
        double overcostSum = 0.0;    // suma de % de sobrecoste en las parejas subóptimas
        double overcostMax = 0.0;
    };

    typedef std::pair<TileCoord, TileCoord> Pair;

    float octile(const TileCoord& a, const TileCoord& b)
    {
        float dx = (float)std::abs(a.x - b.x);
        float dy = (float)std::abs(a.y - b.y);
        return (dx + dy) + (1.41421356f - 2.0f) * std::min(dx, dy);
    }

    std::vector<Pair> makePairs(const World& world, int numPairs, unsigned seed, int minDistance)
    {
        std::vector<Pair> pairs;
        std::mt19937 rng(seed);
        std::uniform_int_distribution<int> rx(0, world.widthTiles - 1);
        std::uniform_int_distribution<int> ry(0, world.heightTiles - 1);
        // Si el mapa no admite parejas tan separadas, se relaja la distancia.
        for (int attempts = 0; (int)pairs.size() < numPairs && attempts < 200000; ++attempts) {
            if (attempts > 0 && attempts % 50000 == 0) {
                minDistance = std::max(1, minDistance / 2);
            }
            TileCoord a(rx(rng), ry(rng));
            TileCoord b(rx(rng), ry(rng));
            if (!world.isWalkable(a.x, a.y) || !world.isWalkable(b.x, b.y)) continue;
            if (octile(a, b) < (float)minDistance) continue;
            if (!findPath(world, PathAlgorithm::BFS, a, b).found) continue;   // alcanzable
            pairs.push_back(Pair(a, b));
        }
        return pairs;
    }

    std::string fixed(double v, int decimals)
    {
        std::ostringstream o;
        o << std::fixed << std::setprecision(decimals) << v;
        return o.str();
    }

} // namespace

std::string runPathfindingBenchmark(const World& world, const std::string& mapName,
    int numPairs, unsigned seed, int repetitions, int minDistance)
{
    std::vector<Pair> pairs = makePairs(world, numPairs, seed, minDistance);
    AlgoStats stats[4];

    for (const Pair& p : pairs) {
        for (int a = 0; a < 4; ++a) {
            // 1) una ejecucion para nodos y coste (deterministas) + calentamiento
            PathResult r = findPath(world, kAlgos[a], p.first, p.second);
            // 2) tiempo: media de `repetitions` ejecuciones
            double t = 0.0;
            for (int k = 0; k < repetitions; ++k) {
                t += findPath(world, kAlgos[a], p.first, p.second).timeUs;
            }
            t /= std::max(1, repetitions);

            stats[a].nodes.add(r.nodesExplored);
            stats[a].time.add(t);
            stats[a].cost.add(r.cost);
            stats[a].costs.push_back(r.cost);
        }
    }

    // Parejas en las que un algoritmo no da el coste optimo (el de Dijkstra).
    for (int a = 0; a < 4; ++a) {
        for (size_t i = 0; i < stats[a].costs.size(); ++i) {
            float opt = stats[kDijkstra].costs[i];
            float c = stats[a].costs[i];
            if (c > opt + 1e-3f) {
                double pct = 100.0 * (c - opt) / opt;
                ++stats[a].suboptimal;
                stats[a].overcostSum += pct;
                stats[a].overcostMax = std::max(stats[a].overcostMax, pct);
            }
        }
    }

    // ---- Markdown ------------------------------------------------------------
    std::ostringstream md;
    md << "# Benchmark de pathfinding - " << mapName << "\n\n";
    md << pairs.size() << " parejas origen/destino (semilla " << seed << ", distancia octil >= "
        << minDistance << " casillas, todas con camino). Tiempo = media de " << repetitions
        << " ejecuciones por pareja, sin registrar la exploracion.\n\n";

    md << "| Algoritmo | Nodos min | Nodos max | Nodos media | Tiempo min (us) | Tiempo max (us) | Tiempo media (us) | Coste min | Coste max | Coste media |\n";
    md << "|---|---|---|---|---|---|---|---|---|---|\n";
    for (int a = 0; a < 4; ++a) {
        const AlgoStats& s = stats[a];
        md << "| " << algorithmName(kAlgos[a])
            << " | " << fixed(s.nodes.mn, 0) << " | " << fixed(s.nodes.mx, 0) << " | " << fixed(s.nodes.avg(), 1)
            << " | " << fixed(s.time.mn, 1) << " | " << fixed(s.time.mx, 1) << " | " << fixed(s.time.avg(), 1)
            << " | " << fixed(s.cost.mn, 2) << " | " << fixed(s.cost.mx, 2) << " | " << fixed(s.cost.avg(), 2)
            << " |\n";
    }

    md << "\n## Optimalidad (respecto al coste de Dijkstra)\n\n";
    md << "| Algoritmo | Parejas no optimas | Sobrecoste medio (solo no optimas) | Sobrecoste max |\n";
    md << "|---|---|---|---|\n";
    for (int a = 0; a < 4; ++a) {
        const AlgoStats& s = stats[a];
        double mean = s.suboptimal > 0 ? s.overcostSum / s.suboptimal : 0.0;
        md << "| " << algorithmName(kAlgos[a]) << " | " << s.suboptimal << " / " << pairs.size()
            << " | " << fixed(mean, 1) << " % | " << fixed(s.overcostMax, 1) << " % |\n";
    }

    md << "\n## Parejas (origen -> destino, en casillas)\n\n";
    for (size_t i = 0; i < pairs.size(); ++i) {
        md << (i + 1) << ". (" << pairs[i].first.x << "," << pairs[i].first.y << ") -> ("
            << pairs[i].second.x << "," << pairs[i].second.y << ")\n";
    }

    std::string text = md.str();
    std::ofstream out("logs/benchmark_" + mapName + ".md");
    if (out.is_open()) {
        out << text;
    }
    return text;
}