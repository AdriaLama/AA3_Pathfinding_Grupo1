/*
 * FILE: scene setup - build a World, place agents, run. This is the file
 * students edit to set up their own scene; engine machinery lives in engine/.
 * FITS IN: main() below is the whole program entry point.
 * EXTEND: add/position agents in the loop below, or give one custom
 * behaviour by editing Agent::update (engine/Agent.cpp).
 */
#include "core/initclose.hpp"
#include "core/logger.hpp"
#include "engine/Game.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>

 // 128: pixel width of a ground tile's iso diamond on screen (halved
 // internally to a 64-unit world tile - see Game::init's WATCH OUT comment).
 // Purely visual; change freely, nothing AI-side depends on the exact number.
#define TILE_SIZE 128

namespace {

    // Nudges (tileX, tileY) to the nearest walkable tile if it's blocked (e.g. a
    // demo spawn point that happens to land on a tree) - searches outward ring
    // by ring so it finds the closest opening rather than a fixed direction.
    void nudgeOffBlockedTile(const World& world, int& tileX, int& tileY)
    {
        if (world.isWalkable(tileX, tileY)) {
            return;
        }
        int maxRadius = std::max(world.widthTiles, world.heightTiles);
        for (int radius = 1; radius <= maxRadius; ++radius) {
            for (int dy = -radius; dy <= radius; ++dy) {
                for (int dx = -radius; dx <= radius; ++dx) {
                    if (std::max(std::abs(dx), std::abs(dy)) != radius) {
                        continue;   // only the outer ring at this radius
                    }
                    if (world.isWalkable(tileX + dx, tileY + dy)) {
                        tileX += dx;
                        tileY += dy;
                        return;
                    }
                }
            }
        }
    }

    // Coloca al ejercito: un soldado en el centro (el lider, indice 0) y
    // reclutas neutrales repartidos por el mapa. Game la llama tras cada loadMap.
    // [AA3 T4] Al final se anaden los enemigos (equipo rojo) con su ruta de patrulla.
    void spawnAgents(World& world)
    {
        world.agents.clear();

        int tileX = world.widthTiles / 2;
        int tileY = world.heightTiles / 2;
        nudgeOffBlockedTile(world, tileX, tileY);
        {
            Agent agent;
            agent.position = world.tileCenter(tileX, tileY);
            agent.initInfluence(world);      // a 0; lo rellena el pathfinding
            world.agents.push_back(agent);   // indice 0 = el jugador / lider
        }

        const float kRecruitSpots[][2] = {
            { 0.15f, 0.15f },{ 0.85f, 0.15f },{ 0.15f, 0.85f },
            { 0.85f, 0.85f },{ 0.50f, 0.88f },
            { 0.30f, 0.50f },{ 0.70f, 0.50f },{ 0.50f, 0.20f },
            { 0.50f, 0.25f },{ 0.10f, 0.80f }
        };
        for (const auto& spot : kRecruitSpots) {
            int rx = (int)(world.widthTiles * spot[0]);
            int ry = (int)(world.heightTiles * spot[1]);
            nudgeOffBlockedTile(world, rx, ry);
            Agent agent;
            agent.recruited = false;
            agent.position = world.tileCenter(rx, ry);
            agent.initInfluence(world);
            world.agents.push_back(agent);
        }

        // [AA3 T4] Equipo rojo: 3 patrullas en bucle (fracciones del mapa).
        const float kRoutes[][4][2] = {
            { { 0.25f,0.25f },{ 0.75f,0.25f },{ 0.75f,0.45f },{ 0.25f,0.45f } },
            { { 0.75f,0.75f },{ 0.25f,0.75f },{ 0.25f,0.55f },{ 0.75f,0.55f } },
            { { 0.60f,0.15f },{ 0.90f,0.50f },{ 0.60f,0.85f },{ 0.40f,0.50f } },
        };
        SteeringPtr patrolSteering = makePatrolSteering((float)world.tileSize);
        for (const auto& route : kRoutes) {
            Agent enemy;
            enemy.team = Team::Red;
            enemy.maxSpeed = 160.0f;                 // mas lentos que el azul
            enemy.maxForce = enemy.maxSpeed * 4.0f;  // misma proporcion que el azul
            enemy.steering = patrolSteering;         // si no, World::update le daria el del ejercito
            for (const auto& p : route) {
                int px = (int)(world.widthTiles * p[0]);
                int py = (int)(world.heightTiles * p[1]);
                nudgeOffBlockedTile(world, px, py);
                enemy.patrolRoute.push_back(world.tileCenter(px, py));
            }
            enemy.position = enemy.patrolRoute[0];
            enemy.patrolIndex = 0;                   // updatePatrols pasa al 1 en el primer frame
            enemy.initInfluence(world);
            world.agents.push_back(enemy);
        }
    }

    // True if the program was started with --windowed (or -w): boot into a
    // 1360x768 window instead of borderless fullscreen. This is the fallback for
    // a machine whose graphics driver or display setup misbehaves fullscreen -
    // F11 toggles the same thing while running.
    bool wantsWindowed(int argc, char* argv[])
    {
        for (int i = 1; i < argc; ++i) {
            if (std::strcmp(argv[i], "--windowed") == 0 || std::strcmp(argv[i], "-w") == 0) {
                return true;
            }
        }
        return false;
    }

    // Checks that we're being run from the project folder, where data/ and logs/
    // live. Launching the .exe from inside bin\Debug\ instead gives a game with
    // no art and no map, which is confusing to debug from the symptoms alone, so
    // say so plainly in the log and on the console instead.
    void warnIfAssetsMissing(const std::string& mapPath)
    {
        FILE* f = fopen(mapPath.c_str(), "r");
        if (f != NULL) {
            fclose(f);
            return;
        }
        std::string msg = "ERROR: cannot find '" + mapPath + "' from the current working directory. "
            "Run the game from the project folder (the one holding data/ and logs/), "
            "not from bin/Debug. In Visual Studio this is the Debugging > Working "
            "Directory setting, already set to the project folder in IsoGame.vcxproj.";
        Logger::Instance()->writeToLog(msg, "runlog.txt");
        fprintf(stderr, "%s\n", msg.c_str());
    }

} // namespace

int main(int argc, char* argv[])
{
    Logger::Instance()->setLoggerDirectory("logs");
    Logger::Instance()->deleteLog("runlog.txt");

    // [AA3] Mapa inicial; con 5 / 6 / 7 se cambia en caliente (ver Game::processInput).
    const std::string kInitialMap = "data/maps/aa3_open.map";
    warnIfAssetsMissing(kInitialMap);

    initSDL((char*)"IsoEngine - AI Sandbox", !wantsWindowed(argc, argv));

    Game game(kInitialMap, TILE_SIZE);
    game.setSpawnCallback(spawnAgents);   // para los cambios de mapa (5/6/7)
    spawnAgents(game.world());            // colocacion inicial
    game.centerCameraOn(game.world().agents[0].position);

    // ... and run. Move the mouse; the agents seek the tile under it,
    // and the trees/blocks from the map file are placed as obstacles.
    game.run();

    closeDownSDL();
    return 0;
}