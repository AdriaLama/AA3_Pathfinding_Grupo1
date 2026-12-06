// ARCHIVO: implementacion de Pathfinding.hpp (BFS, Dijkstra, Greedy, A*).
#include "Pathfinding.hpp"
#include "engine/World.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <queue>

namespace {

    const float kSqrt2 = 1.41421356f;
    const float kInf = std::numeric_limits<float>::infinity();

    // 4 rectas + 4 diagonales.
    const int kDirs[8][2] = {
        { 1, 0 },{ -1, 0 },{ 0, 1 },{ 0, -1 },
        { 1, 1 },{ 1, -1 },{ -1, 1 },{ -1, -1 }
    };

    // Distancia octil: D*(dx+dy) + (D2-2D)*min(dx,dy), con D = 1 y D2 = sqrt(2).
    float octile(int x0, int y0, int x1, int y1)
    {
        float dx = (float)std::abs(x0 - x1);
        float dy = (float)std::abs(y0 - y1);
        return (dx + dy) + (kSqrt2 - 2.0f) * std::min(dx, dy);
    }

    // Nodo de la cola de prioridad. Empate en f -> sale antes el de menor h
    // (el mas cercano al objetivo): reduce el problema del "tie-break".
    struct QNode
    {
        float f;
        float h;
        int   idx;
    };
    struct QCmp
    {
        bool operator()(const QNode& a, const QNode& b) const
        {
            if (a.f != b.f) return a.f > b.f;
            return a.h > b.h;
        }
    };

    // --- Los cuatro algoritmos: solo cambia la politica ------------------------
    class BFS final : public PathfindingAlgorithm
    {
    public:
        PathAlgorithm id() const override { return PathAlgorithm::BFS; }
    protected:
        bool  usesFifo() const override { return true; }
        float priority(float, float) const override { return 0.0f; }   // no se usa
    };

    class Dijkstra final : public PathfindingAlgorithm
    {
    public:
        PathAlgorithm id() const override { return PathAlgorithm::Dijkstra; }
    protected:
        bool  reopensNodes() const override { return true; }
        float priority(float g, float) const override { return g; }
    };

    class Greedy final : public PathfindingAlgorithm
    {
    public:
        PathAlgorithm id() const override { return PathAlgorithm::Greedy; }
    protected:
        float priority(float, float h) const override { return h; }
    };

    class AStar final : public PathfindingAlgorithm
    {
    public:
        PathAlgorithm id() const override { return PathAlgorithm::AStar; }
    protected:
        bool  reopensNodes() const override { return true; }
        float priority(float g, float h) const override { return g + h; }
    };

} // namespace

const char* algorithmName(PathAlgorithm a)
{
    switch (a) {
    case PathAlgorithm::BFS:      return "BFS";
    case PathAlgorithm::Dijkstra: return "Dijkstra";
    case PathAlgorithm::Greedy:   return "Greedy";
    default:                      return "A*";
    }
}

PathAlgorithm nextAlgorithm(PathAlgorithm a)
{
    switch (a) {
    case PathAlgorithm::BFS:      return PathAlgorithm::Dijkstra;
    case PathAlgorithm::Dijkstra: return PathAlgorithm::Greedy;
    case PathAlgorithm::Greedy:   return PathAlgorithm::AStar;
    default:                      return PathAlgorithm::BFS;
    }
}

std::unique_ptr<PathfindingAlgorithm> makePathfinder(PathAlgorithm a)
{
    switch (a) {
    case PathAlgorithm::BFS:      return std::make_unique<BFS>();
    case PathAlgorithm::Dijkstra: return std::make_unique<Dijkstra>();
    case PathAlgorithm::Greedy:   return std::make_unique<Greedy>();
    default:                      return std::make_unique<AStar>();
    }
}

PathResult findPath(const World& world, PathAlgorithm algo, TileCoord start, TileCoord goal,
    const PathOptions& options)
{
    return makePathfinder(algo)->findPath(world, start, goal, options);
}

PathResult PathfindingAlgorithm::findPath(const World& world, TileCoord start, TileCoord goal,
    const PathOptions& options) const
{
    PathResult res;
    if (!world.isWalkable(start.x, start.y) || !world.isWalkable(goal.x, goal.y)) {
        return res;   // found = false
    }

    auto t0 = std::chrono::steady_clock::now();

    const int W = world.widthTiles;
    const int H = world.heightTiles;
    const int N = W * H;
    std::vector<int>     cameFrom(N, -1);   // -1 = aun no descubierto
    std::vector<float>   g(N, kInf);        // coste acumulado desde el origen
    std::vector<uint8_t> closed(N, 0);      // ya expandido

    const int s = start.y * W + start.x;
    const int t = goal.y * W + goal.x;
    const bool fifoMode = usesFifo();
    const bool reopen = reopensNodes();

    std::queue<int> fifo;
    std::priority_queue<QNode, std::vector<QNode>, QCmp> open;

    auto push = [&](int i, float gi) {
        if (fifoMode) {
            fifo.push(i);
        }
        else {
            float h = octile(i % W, i / W, goal.x, goal.y);
            open.push({ priority(gi, h), h, i });
        }
        };

    g[s] = 0.0f;
    cameFrom[s] = s;
    push(s, 0.0f);

    bool reached = false;
    while (true) {
        int cur;
        if (fifoMode) {
            if (fifo.empty()) break;
            cur = fifo.front();
            fifo.pop();
        }
        else {
            if (open.empty()) break;
            cur = open.top().idx;
            open.pop();
            if (closed[cur]) continue;   // entrada obsoleta (se reinserto con mejor g)
        }

        closed[cur] = 1;
        ++res.nodesExplored;
        const int cx = cur % W;
        const int cy = cur / W;
        if (options.recordExploration) {
            res.explorationOrder.push_back(TileCoord(cx, cy));
        }
        if (cur == t) {
            reached = true;   // salida anticipada (early exit)
            break;
        }

        for (const auto& d : kDirs) {
            const int nx = cx + d[0];
            const int ny = cy + d[1];
            if (!world.isWalkable(nx, ny)) continue;
            const bool diagonal = (d[0] != 0 && d[1] != 0);
            // Sin cortar esquinas: las dos ortogonales tambien deben ser libres.
            if (diagonal && (!world.isWalkable(cx + d[0], cy) || !world.isWalkable(cx, cy + d[1]))) {
                continue;
            }
            const int ni = ny * W + nx;
            if (closed[ni]) continue;

            const float extra = options.extraCost ? options.extraCost(nx, ny) : 0.0f;
            const float step = (diagonal ? kSqrt2 : 1.0f) * (1.0f + extra);
            const float ng = g[cur] + step;

            if (reopen) {
                if (ng >= g[ni]) continue;          // Dijkstra / A*: solo si mejora
            }
            else {
                if (cameFrom[ni] != -1) continue;   // BFS / Greedy: primer descubrimiento
            }
            g[ni] = ng;
            cameFrom[ni] = cur;
            push(ni, ng);
        }
    }

    if (reached) {
        res.found = true;
        res.cost = g[t];
        for (int i = t; i != s; i = cameFrom[i]) {
            res.path.push_back(TileCoord(i % W, i / W));
        }
        res.path.push_back(start);
        std::reverse(res.path.begin(), res.path.end());
    }

    auto t1 = std::chrono::steady_clock::now();
    res.timeUs = std::chrono::duration<double, std::micro>(t1 - t0).count();
    return res;
}