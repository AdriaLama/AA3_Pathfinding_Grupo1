// ARCHIVO: implementacion de Tsp.hpp.
#include "Tsp.hpp"
#if __has_include("World.hpp")
#include "World.hpp"
#elif __has_include("Engine/World.hpp")
#include "Engine/World.hpp"
#else
#include "../engine/World.hpp"
#endif
#include <algorithm>
#include <chrono>
#include <limits>
#include <numeric>

namespace {

    const float kInf = std::numeric_limits<float>::infinity();

    double elapsedUs(std::chrono::steady_clock::time_point t0)
    {
        return std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();
    }

} // namespace

DistanceMatrix buildDistanceMatrix(const World& world, const TspProblem& problem)
{
    auto t0 = std::chrono::steady_clock::now();

    const int K = problem.K();
    DistanceMatrix m;
    m.n = K + 2;
    m.d.assign((size_t)m.n * m.n, kInf);

    std::vector<TileCoord> pts;
    pts.push_back(problem.start);
    for (const TileCoord& f : problem.flags) pts.push_back(f);
    pts.push_back(problem.goal);

    for (int i = 0; i < m.n; ++i) {
        m.d[(size_t)i * m.n + i] = 0.0f;
    }
    for (int i = 0; i < m.n; ++i) {
        for (int j = i + 1; j < m.n; ++j) {
            // origen<->destino solo hace falta si no hay banderas
            if (i == 0 && j == K + 1 && K > 0) continue;
            PathResult r = findPath(world, PathAlgorithm::AStar, pts[i], pts[j]);   // sin registrar exploracion
            ++m.searches;
            float c = r.found ? r.cost : kInf;
            m.d[(size_t)i * m.n + j] = c;
            m.d[(size_t)j * m.n + i] = c;   // simetrica
            if (!r.found) m.allReachable = false;
        }
    }

    m.timeUs = elapsedUs(t0);
    return m;
}

TspResult solveBruteForce(const DistanceMatrix& m, int K)
{
    TspResult res;
    if (K < 0 || K > kTspMaxBruteForceK || m.n != K + 2) {
        return res;   // valid = false
    }
    auto t0 = std::chrono::steady_clock::now();

    const int n = m.n;
    const float* d = m.d.data();
    std::vector<int> perm(K);
    std::iota(perm.begin(), perm.end(), 0);   // 0,1,...,K-1: ordenadas para next_permutation

    float best = kInf;
    std::vector<int> bestPerm = perm;
    long long count = 0;
    do {
        float c = 0.0f;
        int prev = 0;
        for (int i = 0; i < K; ++i) {
            int next = perm[i] + 1;
            c += d[(size_t)prev * n + next];
            prev = next;
        }
        c += d[(size_t)prev * n + (K + 1)];
        ++count;
        if (c < best) {
            best = c;
            bestPerm = perm;
        }
    } while (std::next_permutation(perm.begin(), perm.end()));

    res.valid = (best < kInf);
    res.order = bestPerm;
    res.cost = best;
    res.evaluated = count;
    res.timeUs = elapsedUs(t0);
    return res;
}

TspResult solveNearestNeighbour(const DistanceMatrix& m, int K)
{
    TspResult res;
    if (K < 0 || m.n != K + 2) {
        return res;
    }
    auto t0 = std::chrono::steady_clock::now();

    std::vector<char> visited(K, 0);
    int cur = 0;
    float cost = 0.0f;
    bool ok = true;
    for (int step = 0; step < K; ++step) {
        int bestFlag = -1;
        float bestD = kInf;
        for (int f = 0; f < K; ++f) {
            if (visited[f]) continue;
            float dist = m.at(cur, f + 1);
            if (dist < bestD) {
                bestD = dist;
                bestFlag = f;
            }
        }
        if (bestFlag < 0) { ok = false; break; }   // ninguna bandera alcanzable
        visited[bestFlag] = 1;
        res.order.push_back(bestFlag);
        cost += bestD;
        cur = bestFlag + 1;
    }
    if (ok) {
        float last = m.at(cur, K + 1);
        if (last >= kInf) ok = false;
        cost += last;
    }

    res.valid = ok;
    res.cost = ok ? cost : kInf;
    res.evaluated = 1;
    res.timeUs = elapsedUs(t0);
    return res;
}

std::vector<TileCoord> buildTourPath(const World& world, const TspProblem& problem,
    const std::vector<int>& order, float* costOut)
{
    std::vector<TileCoord> pts;
    pts.push_back(problem.start);
    for (int f : order) pts.push_back(problem.flags[f]);
    pts.push_back(problem.goal);

    std::vector<TileCoord> full;
    float total = 0.0f;
    for (size_t i = 0; i + 1 < pts.size(); ++i) {
        PathResult leg = findPath(world, PathAlgorithm::AStar, pts[i], pts[i + 1]);
        if (!leg.found) {
            if (costOut) *costOut = kInf;
            return std::vector<TileCoord>();
        }
        total += leg.cost;
        // el primer punto de cada tramo (salvo el primero) repite el ultimo del anterior
        full.insert(full.end(), leg.path.begin() + (i == 0 ? 0 : 1), leg.path.end());
    }
    if (costOut) *costOut = total;
    return full;
}