// ARCHIVO: implementacion de TspBenchmark.hpp.
#include "TspBenchmark.hpp"
#include "Tsp.hpp"
#if __has_include("World.hpp")
#include "World.hpp"
#elif __has_include("Engine/World.hpp")
#include "Engine/World.hpp"
#else
#include "../engine/World.hpp"
#endif
#include <algorithm>
#include <fstream>
#include <iomanip>
#include <random>
#include <sstream>
#include <vector>

namespace {

    const double kFrameUs = 16000.0;       // 16 ms
    const double kSkipEstimateUs = 2.0e6;  // no se mide una K si se estima > 2 s por instancia
    const double kFewInstancesUs = 5.0e5;  // si se estima > 0.5 s, solo 1 instancia

    struct Row
    {
        int       K = 0;
        int       instances = 0;
        bool      measured = false;
        double    matrixUs = 0, bruteUs = 0, nnUs = 0;
        double    optCost = 0, nnCost = 0, ratioAvg = 0, ratioMax = 0;
    };

    long long factorial(int k)
    {
        long long f = 1;
        for (int i = 2; i <= k; ++i) f *= i;
        return f;
    }

    // Origen, destino y `maxK` banderas aleatorias, todos caminables y
    // alcanzables desde el origen (por tanto, entre si).
    TspProblem makeInstance(const World& world, unsigned seed, int maxK)
    {
        std::mt19937 rng(seed);
        std::uniform_int_distribution<int> rx(0, world.widthTiles - 1);
        std::uniform_int_distribution<int> ry(0, world.heightTiles - 1);

        auto walkable = [&]() {
            TileCoord t;
            do { t = TileCoord(rx(rng), ry(rng)); } while (!world.isWalkable(t.x, t.y));
            return t;
            };

        TspProblem p;
        p.start = walkable();
        auto reachable = [&](const TileCoord& t) {
            return findPath(world, PathAlgorithm::BFS, p.start, t).found;
            };
        do { p.goal = walkable(); } while (p.goal == p.start || !reachable(p.goal));
        while ((int)p.flags.size() < maxK) {
            TileCoord t = walkable();
            if (t == p.start || t == p.goal) continue;
            if (std::find(p.flags.begin(), p.flags.end(), t) != p.flags.end()) continue;
            if (!reachable(t)) continue;
            p.flags.push_back(t);
        }
        return p;
    }

    std::string fixed(double v, int decimals)
    {
        std::ostringstream o;
        o << std::fixed << std::setprecision(decimals) << v;
        return o.str();
    }

} // namespace

std::string runTspScalingBenchmark(const World& world, const std::string& mapName,
    int instances, unsigned seed)
{
    const int maxK = kTspMaxBruteForceK;

    // Mismas instancias para todos los K: las banderas de K son las K primeras.
    std::vector<TspProblem> full;
    for (int i = 0; i < instances; ++i) {
        full.push_back(makeInstance(world, seed + 1000u * (unsigned)i, maxK));
    }

    std::vector<Row> rows;
    double prevBruteUs = 0.0;
    for (int K = 1; K <= maxK; ++K) {
        Row row;
        row.K = K;

        double estimate = (K > 1) ? prevBruteUs * K : 0.0;   // 5! = 5 * 4!, etc.
        if (estimate > kSkipEstimateUs) {
            rows.push_back(row);   // measured = false
            continue;
        }
        const int n = (estimate > kFewInstancesUs) ? 1 : instances;
        row.instances = n;

        for (int i = 0; i < n; ++i) {
            TspProblem p = full[i];
            p.flags.resize(K);

            // Matriz: media de 3 construcciones.
            DistanceMatrix m = buildDistanceMatrix(world, p);
            double matrixSum = m.timeUs;
            for (int r = 0; r < 2; ++r) matrixSum += buildDistanceMatrix(world, p).timeUs;

            // Fuerza bruta: media de 20 si es rapida (<2 ms), una sola si no.
            TspResult bf = solveBruteForce(m, K);
            double bfTime = bf.timeUs;
            if (bfTime < 2000.0) {
                double sum = bfTime;
                for (int r = 0; r < 19; ++r) sum += solveBruteForce(m, K).timeUs;
                bfTime = sum / 20.0;
            }

            // Vecino mas cercano: tarda microsegundos, media de 200.
            TspResult nn = solveNearestNeighbour(m, K);
            double nnSum = nn.timeUs;
            for (int r = 0; r < 199; ++r) nnSum += solveNearestNeighbour(m, K).timeUs;

            row.matrixUs += matrixSum / 3.0;
            row.bruteUs += bfTime;
            row.nnUs += nnSum / 200.0;
            row.optCost += bf.cost;
            row.nnCost += nn.cost;
            double ratio = nn.cost / bf.cost;
            row.ratioAvg += ratio;
            row.ratioMax = std::max(row.ratioMax, ratio);
        }
        row.matrixUs /= n;
        row.bruteUs /= n;
        row.nnUs /= n;
        row.optCost /= n;
        row.nnCost /= n;
        row.ratioAvg /= n;
        row.measured = true;
        prevBruteUs = row.bruteUs;
        rows.push_back(row);
    }

    // Primera K con la fuerza bruta (sola, y con la matriz) por encima de 16 ms.
    int firstBrute = -1, firstTotal = -1;
    for (const Row& r : rows) {
        if (!r.measured) continue;
        if (firstBrute < 0 && r.bruteUs > kFrameUs) firstBrute = r.K;
        if (firstTotal < 0 && r.bruteUs + r.matrixUs > kFrameUs) firstTotal = r.K;
    }

    std::ostringstream md;
    md << "# Benchmark TSP (banderas) - " << mapName << "\n\n";
#ifdef NDEBUG
    md << "Compilacion: Release.\n\n";
#else
    md << "Compilacion: DEBUG (los tiempos estan inflados; repite en Release para la memoria).\n\n";
#endif
    md << instances << " instancias por K (semilla " << seed << "): origen, destino y K banderas aleatorios y alcanzables;"
        << " las banderas de K son las primeras K de la lista de cada instancia. Tiempos = media de las instancias."
        << " Matriz = coste de calcular las distancias con A*; Fuerza bruta y Vecino = solo resolver el orden.\n\n";

    md << "| K | K! | Inst. | Matriz A* (us) | Fuerza bruta (us) | Vecino cercano (us) | Coste optimo | Coste vecino | Vecino/optimo (media) | Vecino/optimo (max) | Fuerza bruta > 16 ms |\n";
    md << "|---|---|---|---|---|---|---|---|---|---|---|\n";
    for (const Row& r : rows) {
        if (!r.measured) {
            md << "| " << r.K << " | " << factorial(r.K) << " | - | - | no medida (>2 s estimado) | - | - | - | - | - | si |\n";
            continue;
        }
        md << "| " << r.K << " | " << factorial(r.K) << " | " << r.instances
            << " | " << fixed(r.matrixUs, 1) << " | " << fixed(r.bruteUs, 1) << " | " << fixed(r.nnUs, 2)
            << " | " << fixed(r.optCost, 2) << " | " << fixed(r.nnCost, 2)
            << " | " << fixed(r.ratioAvg, 3) << " | " << fixed(r.ratioMax, 3)
            << " | " << (r.bruteUs > kFrameUs ? "si" : "no") << " |\n";
    }

    md << "\n";
    if (firstBrute > 0)
        md << "- Primera K en la que la fuerza bruta (solo resolver) supera los 16 ms: **K = " << firstBrute << "**.\n";
    else
        md << "- La fuerza bruta no supera los 16 ms en ninguna K medida.\n";
    if (firstTotal > 0)
        md << "- Primera K en la que matriz + fuerza bruta supera los 16 ms: **K = " << firstTotal << "**.\n";

    std::string text = md.str();
    std::ofstream out("logs/tsp_" + mapName + ".md");
    if (out.is_open()) {
        out << text;
    }
    return text;
}