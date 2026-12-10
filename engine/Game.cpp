// FILE: Game implementation - main loop, rendering, input, animation wiring.
// FITS IN: see Game.hpp for the class contract; this file is the "how".
// EXTEND: see the EXTEND-tagged spots below - processInput's key chain,
// drawDecal's switch, weaponSuffix's switch, and drawObject's ObjectType
// switch are the most common places to hook in new behaviour.
#include "Game.hpp"
#include "DebugDraw.hpp"
#include "MapLoader.hpp"
#include "Benchmark.hpp"
#include "TspBenchmark.hpp"
#include "Patrol.hpp"
#include "../core/renderer.hpp"
#include "../core/texture.hpp"
#include "../core/deltatimer.hpp"
#include "../core/logger.hpp"
#include <SDL2/SDL.h>
#include <string>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <vector>
#include <algorithm>
#include <sstream>

namespace {

    // [AA3 T4] Replanificacion
    const float  kReplanCooldown = 0.5f;   // s minimos entre replanificaciones por trigger
    const float  kReplanPeriod = 2.0f;   // s: trigger de temporizador
    const size_t kNearWaypoints = 8;      // "tramo cercano" del camino
    const float  kDangerInfluence = 0.5f;   // influencia que invalida el tramo cercano
    const float  kBlockRadius = 1.5f;   // casillas: enemigo "encima" del camino

    // Cheap integer hash (no state, no lookup table) used to derive per-tile
    // ground variation deterministically from tile coordinates alone - the same
    // tile always looks the same, with nothing stored per-tile.
    uint32_t hashTile(int x, int y, uint32_t seed)
    {
        uint32_t h = (uint32_t)(x * 374761393) ^ (uint32_t)(y * 668265263) ^ seed;
        h = (h ^ (h >> 13)) * 1274126177u;
        return h ^ (h >> 16);
    }

    // Ground is a single flat colour, code-drawn (no texture): a dark olive,
    // with the grid dots a clearly lighter step of the same hue so they stay
    // legible against the ground's own per-tile jitter.
    const SDL_Color kGroundBase = { 0x48, 0x53, 0x3F, 255 };
    const SDL_Color kGridColor = { 0x6B, 0x7C, 0x5E, 255 };

    Uint8 clampByte(int v) { return (Uint8)std::max(0, std::min(255, v)); }

    // One asset's worth of flatness fixed by maths: +/-3 luminance per tile so
    // the ground isn't a single dead-flat colour, with zero extra art.
    SDL_Color jitteredGroundColor(int tx, int ty)
    {
        int jitter = (int)(hashTile(tx, ty, 0) % 7) - 3;   // -3..+3
        return SDL_Color{ clampByte(kGroundBase.r + jitter),
                           clampByte(kGroundBase.g + jitter),
                           clampByte(kGroundBase.b + jitter), 255 };
    }

    // A handful of decals (cracks / worn patches) scattered across the map by
    // the same per-tile hash - variety without a second art asset.
    // `decalModulus` is chosen so roughly 8 tiles map-wide get one, regardless
    // of map size.
    void drawDecal(int tx, int ty, int sx, int sy, float halfW, float halfH, int decalModulus)
    {
        if (hashTile(tx, ty, 0xD3CA1u) % decalModulus != 0) {
            return;
        }
        SDL_Renderer* r = Renderer::Instance()->getRenderer();
        int kind = (int)(hashTile(tx, ty, 0xF00Du) % 2);
        // EXTEND: add a new decal kind here (bump the % 2 above to match the new
        // case count) - each case just needs to draw around (sx, sy) at a scale
        // relative to halfW/halfH so it stays proportional to the tile size.
        switch (kind) {
        case 0: {   // crack: a short dark zigzag
            SDL_SetRenderDrawColor(r, 0x2E, 0x36, 0x28, 255);
            int x0 = sx - (int)(halfW * 0.3f), y0 = sy;
            int x1 = sx, y1 = sy - (int)(halfH * 0.25f);
            int x2 = sx + (int)(halfW * 0.3f), y2 = sy + (int)(halfH * 0.15f);
            SDL_RenderDrawLine(r, x0, y0, x1, y1);
            SDL_RenderDrawLine(r, x1, y1, x2, y2);
            break;
        }
        default: {   // worn patch: a small pale diamond
            SDL_Color patch = { 0x5F, 0x6B, 0x50, 255 };
            DebugDraw::filledDiamond(sx, sy, (int)(halfW * 0.4f), (int)(halfH * 0.4f), patch);
            break;
        }
        }
    }

    // A single grid corner dot, faded out with distance from the cursor so the
    // grid reads as a subtle cursor-local aid rather than a permanent overlay.
    void drawGridDot(int sx, int sy, int mouseX, int mouseY)
    {
        float dx = (float)(sx - mouseX);
        float dy = (float)(sy - mouseY);
        float dist = std::sqrt(dx * dx + dy * dy);
        const float fadeRadius = 700.0f;
        float t = 1.0f - std::min(dist / fadeRadius, 1.0f);   // 1 near cursor, 0 far away
        Uint8 alpha = (Uint8)(t * 255.0f);
        if (alpha == 0) {
            return;
        }
        SDL_Renderer* r = Renderer::Instance()->getRenderer();
        SDL_SetRenderDrawBlendMode(r, SDL_BLENDMODE_BLEND);
        SDL_SetRenderDrawColor(r, kGridColor.r, kGridColor.g, kGridColor.b, alpha);
        SDL_Rect dot = { sx - 2, sy - 2, 4, 4 };
        SDL_RenderFillRect(r, &dot);
        SDL_SetRenderDrawBlendMode(r, SDL_BLENDMODE_NONE);
    }

    // Character art: the "FREE Animated Isometric Hero" pack (data/x180p_Spritesheets).
    // 16 facing directions at a 22.5-degree step, each direction its own pair of
    // files - a Body sheet and a separate Shadow sheet sharing the same frame
    // grid - per animation set. Frames are packed in a fixed-size grid (not a
    // single row): 180x180 cells, row-major, however many rows/cols the sheet
    // holds for that animation.
    //
    // Only Idle, WalkForward and Attack are wired up; Death/Jump/Run/Draw/Hit/
    // Strafe/WalkBack are also in data/ if you want to add them. The facing index (0..15) doubles as the angle
    // suffix via angleSuffix() below, and matches the pack's own convention:
    // 0 = up/north, going clockwise.
    const int   kNumDirections = 16;
    const int   kSpriteFrameSize = 180;
    const float kMovingSpeed = 5.0f;   // below this, the agent is "idle"

    // Weapon variant -> the pack's filename suffix ("Idle_<suffix>", ...).
    // There is no Attack_Unarmed sheet, so Unarmed has no attack animation.
    // EXTEND: adding a Weapon (Game.hpp) means a case here (must match a real
    // data/x180p_Spritesheets/<Set>_<Suffix> folder) and adding it to the
    // preload loop in Game::init below.
    const char* weaponSuffix(Weapon w)
    {
        switch (w) {
        case Weapon::Sword: return "Sword";
        case Weapon::Bow:   return "Bow";
        default:            return "Unarmed";
        }
    }
    bool weaponHasAttack(Weapon w) { return w != Weapon::Unarmed; }

    // Sprite anchor within a 180x180 frame: where the character's feet/shadow
    // touch the ground. Measured from the Shadow layer's ground-contact point,
    // which sits at a fixed pixel offset for every frame of a given animation
    // (idle) and only wobbles a few px with the baked walk-cycle gait - stable
    // enough for a single constant.
    const float kSpriteAnchorX = 90.0f;   // horizontal centre of the 180px-wide cell
    const float kSpriteAnchorY = 142.0f;  // ground line, ~38px up from the cell's bottom edge

    // "000".."337": the pack's angle suffix for facing index 0..15.
    std::string angleSuffix(int dir)
    {
        char buf[4];
        std::snprintf(buf, sizeof(buf), "%03d", (int)(dir * (360.0f / kNumDirections)));
        return std::string(buf);
    }

    // Slice a sheet into its frame grid: fixed-size cells, row-major.
    std::vector<SDL_Rect> gridFrames(const Texture* sheet, int frameSize)
    {
        std::vector<SDL_Rect> frames;
        if (sheet == nullptr) {
            return frames;
        }
        int cols = sheet->width / frameSize;
        int rows = sheet->height / frameSize;
        for (int row = 0; row < rows; ++row) {
            for (int col = 0; col < cols; ++col) {
                SDL_Rect r;
                setupRect(&r, col * frameSize, row * frameSize, frameSize, frameSize);
                frames.push_back(r);
            }
        }
        return frames;
    }

    // Map a screen-space direction vector to one of the kNumDirections facing
    // codes (0 = up/north, clockwise), matching the sprite pack's own angles.
    int dirFromScreenVec(float sx, float sy)
    {
        // Screen space has +x right and +y down. Up is screen direction (0,-1).
        float deg = std::atan2(sy, sx) * 180.0f / 3.14159265f; // 0 = right
        float shifted = deg + 90.0f;                           // Up -> 0
        if (shifted < 0.0f) {
            shifted += 360.0f;
        }
        float step = 360.0f / kNumDirections;
        return (int)((shifted + step * 0.5f) / step) % kNumDirections;
    }

} // namespace

Game::Game(int mapWidthTiles, int mapHeightTiles, int tileSize)
{
    init(mapWidthTiles, mapHeightTiles, tileSize);
}

Game::Game(const std::string& mapPath, int tileSize)
{
    currentMapPath_ = mapPath;
    MapData map;
    loadMapFile(mapPath, map);   // on failure: defaults (64x64, no objects)
    init(map.width, map.height, tileSize);
    addMapObjects(map);
}

// [AA3 T2] Coloca los objetos del mapa. Las banderas son "tile 0 x y": World::addObject
// las bloquearia como cualquier objeto, pero son puntos de paso, asi que se
// desbloquean y se guardan en flags_.
void Game::addMapObjects(const MapData& map)
{
    flags_.clear();
    pendingFlags_.clear();
    tourPath_.clear();
    tourFlagOrder_.clear();
    for (const MapObjectSpec& spec : map.objects) {
        world_.addObject(spec.type, spec.tileX, spec.tileY, spec.tileIndex);
        if (spec.type == ObjectType::TilesetTile && spec.tileIndex == 0 &&
            world_.inBounds(spec.tileX, spec.tileY)) {
            world_.setBlocked(spec.tileX, spec.tileY, false);
            flags_.push_back(TileCoord(spec.tileX, spec.tileY));
        }
    }
}

void Game::loadMap(const std::string& mapPath)
{
    MapData map;
    if (!loadMapFile(mapPath, map)) {
        Logger::Instance()->writeToLog("[AA3] no se pudo cargar el mapa: " + mapPath, "runlog.txt");
        return;   // se queda el mapa actual
    }
    int tileSize = world_.tileSize;   // el valor ya "halved" por isoMapCreateEmptyMap
    world_ = World(map.width, map.height, tileSize);
    addMapObjects(map);
    if (spawnCallback_) {
        spawnCallback_(world_);
    }
    currentMapPath_ = mapPath;
    // El plan anterior era de otro mapa.
    hasPlan_ = false;
    lastPath_ = PathResult();
    selectedAgentIndex_ = 0;
    hasClickTile_ = false;   // [AA3 T3]
    timeSinceReplan_ = 0.0f; // [AA3 T4]
    if (!world_.agents.empty()) {
        centerCameraOn(world_.agents[0].position);
    }
    Logger::Instance()->writeToLog("[AA3] mapa cargado: " + mapPath, "runlog.txt");
}

void Game::init(int mapWidthTiles, int mapHeightTiles, int tileSize)
{
    // Isometric engine + tile-set-only isoMap (the actual tile grid is World's).
    iso_ = isoEngineNewIsoEngine();
    iso_->isoMap = isoMapCreateEmptyMap(tileSize);

    // Tiles. The tile set doubles as the sprite source for one-tile objects
    // (cube, fences, ...) placed via 'block'/'tile' map directives.
    texturePool_.AddTexture("data/isotiles.png");
    tilesetTex_ = texturePool_.GetTexture("isotiles.png");
    isoMapLoadTileSet(iso_->isoMap, tilesetTex_, 64, 80);

    // Character sprite sheets for the weapon agents start with. The other
    // weapons' sheets load the first time something asks for them (Tab, or a
    // new agent) - see ensureWeaponTextures, and the WATCH OUT on its
    // declaration in Game.hpp for why they aren't all loaded here.
    ensureWeaponTextures(Weapon::Unarmed);

    // Tall billboard object sprite (trees).
    texturePool_.AddTexture("data/isotree.png");
    treeTex_ = texturePool_.GetTexture("isotree.png");

    isoEngineSetGameMode(iso_, GAME_MODE_OVERVIEW);

    // WATCH OUT: isoMapCreateEmptyMap halves tileSize internally, so
    // iso_->isoMap->tileSize is NOT the value passed into this function -
    // World must read the post-halving value back out, not the parameter.
    world_ = World(mapWidthTiles, mapHeightTiles, iso_->isoMap->tileSize);

    // Start with the mouse away from the screen edges, otherwise wherever the
    // OS cursor happened to be when the fullscreen window opened can trigger
    // edge-scroll immediately and the view drifts before you've touched anything.
    SDL_WarpMouseInWindow(Renderer::Instance()->getWindow(), WINDOW_WIDTH / 2, WINDOW_HEIGHT / 2);

    DeltaTimer::Instance()->deltaTimerInit();
}

Game::~Game()
{
    if (iso_ != nullptr) {
        isoEngineFreeIsoEngine(iso_);
    }
}

void Game::showLoadingScreen(const std::string& what, float progress)
{
    SDL_Renderer* r = Renderer::Instance()->getRenderer();

    // Pump the event queue. Without this, Windows sees a program that hasn't
    // touched its message queue in seconds, greys the window out and labels
    // it "Not responding" - which is exactly what a slow asset load used to
    // look like: a black window that ignored Esc and couldn't be closed.
    SDL_Event event;
    while (SDL_PollEvent(&event)) {
        if (event.type == SDL_QUIT) {
            running_ = false;   // run() then returns immediately
        }
        else if ((event.type == SDL_KEYDOWN || event.type == SDL_KEYUP) &&
            event.key.keysym.scancode == SDL_SCANCODE_ESCAPE) {
            running_ = false;
        }
    }

    SDL_SetRenderDrawColor(r, 0x1e, 0x1e, 0x1e, 0xFF);
    SDL_RenderClear(r);

    // A bar across the middle of whatever size the window turned out to be.
    float clamped = std::max(0.0f, std::min(progress, 1.0f));
    int barW = (int)(WINDOW_WIDTH * 0.5f);
    int barH = 18;
    int barX = (WINDOW_WIDTH - barW) / 2;
    int barY = (WINDOW_HEIGHT - barH) / 2;

    SDL_Rect frame = { barX - 2, barY - 2, barW + 4, barH + 4 };
    SDL_SetRenderDrawColor(r, 0x6B, 0x7C, 0x5E, 0xFF);
    SDL_RenderDrawRect(r, &frame);

    SDL_Rect fill = { barX, barY, (int)(barW * clamped), barH };
    SDL_SetRenderDrawColor(r, 0x8F, 0xB3, 0x6E, 0xFF);
    SDL_RenderFillRect(r, &fill);

    SDL_RenderPresent(r);

    (void)what;   // label is for the log line in ensureWeaponTextures
}

void Game::ensureWeaponTextures(Weapon weapon)
{
    // Already loaded? Nothing to do - this is called on every animator
    // rebuild, not just the first one.
    for (Weapon loaded : loadedWeapons_) {
        if (loaded == weapon) {
            return;
        }
    }
    loadedWeapons_.push_back(weapon);

    // Idle + WalkForward (+ Attack where the weapon has one), Body + Shadow,
    // all 16 facing directions:
    // data/x180p_Spritesheets/<Set>_<Weapon>/<Set>_<Weapon>_<Layer>_<angle>.png
    std::vector<std::string> sets = { std::string("Idle_") + weaponSuffix(weapon),
                                      std::string("WalkForward_") + weaponSuffix(weapon) };
    if (weaponHasAttack(weapon)) {
        sets.push_back(std::string("Attack_") + weaponSuffix(weapon));
    }

    std::string label = std::string("Loading ") + weaponSuffix(weapon) + " sprites";
    Logger::Instance()->writeToLog(label + "...", "runlog.txt");

    int total = (int)sets.size() * kNumDirections * 2;
    int done = 0;
    for (const std::string& set : sets) {
        std::string dir = "data/x180p_Spritesheets/" + set + "/";
        for (int d = 0; d < kNumDirections; ++d) {
            std::string angle = angleSuffix(d);
            texturePool_.AddTexture(dir + set + "_Body_" + angle + ".png");
            texturePool_.AddTexture(dir + set + "_Shadow_" + angle + ".png");
            done += 2;
            // Every 8th sheet: redraw the bar and let the OS see us alive.
            // Not every sheet - with vsync on, each present costs a frame.
            if (done % 8 == 0) {
                showLoadingScreen(label, (float)done / (float)total);
            }
        }
    }
}

Animator Game::makeCharacterAnimator(Weapon weapon)
{
    // Build a walk + idle + (if the weapon has one) attack animation for each
    // of the 16 directions. Each animation's frame grid is read straight off
    // its sheet's pixel size (gridFrames), so per-animation frame counts (16
    // for idle, 24 for walk/attack) just work without hardcoding them here.
    // EXTEND: Death/Jump/Run/Draw/Hit/Strafe/WalkBack - add more sets here
    // once the engine has a reason to play them, then select them in
    // updateAnimations (below) the same way "walk"/"idle"/"attack" are.
    // The sheets this animator is about to look up may not be in the pool
    // yet (only the starting weapon's are preloaded) - pull them in first.
    ensureWeaponTextures(weapon);

    Animator anim;
    std::string idleSet = std::string("Idle_") + weaponSuffix(weapon);
    std::string walkSet = std::string("WalkForward_") + weaponSuffix(weapon);
    std::string attackSet = std::string("Attack_") + weaponSuffix(weapon);

    for (int d = 0; d < kNumDirections; ++d) {
        std::string angle = angleSuffix(d);

        Texture* walkBody = texturePool_.GetTexture(walkSet + "_Body_" + angle + ".png");
        Texture* walkShadow = texturePool_.GetTexture(walkSet + "_Shadow_" + angle + ".png");
        if (walkBody != nullptr) {
            Animation walk;
            walk.sheet = walkBody;
            walk.shadowSheet = walkShadow;
            walk.frameSeconds = 0.03f;
            walk.loop = true;
            walk.frames = gridFrames(walkBody, kSpriteFrameSize);
            anim.add("walk" + std::to_string(d), walk);
        }

        Texture* idleBody = texturePool_.GetTexture(idleSet + "_Body_" + angle + ".png");
        Texture* idleShadow = texturePool_.GetTexture(idleSet + "_Shadow_" + angle + ".png");
        if (idleBody != nullptr) {
            Animation idle;
            idle.sheet = idleBody;
            idle.shadowSheet = idleShadow;
            idle.frameSeconds = 0.08f;
            idle.loop = true;
            idle.frames = gridFrames(idleBody, kSpriteFrameSize);
            anim.add("idle" + std::to_string(d), idle);
        }

        if (weaponHasAttack(weapon)) {
            Texture* attackBody = texturePool_.GetTexture(attackSet + "_Body_" + angle + ".png");
            Texture* attackShadow = texturePool_.GetTexture(attackSet + "_Shadow_" + angle + ".png");
            if (attackBody != nullptr) {
                Animation attack;
                attack.sheet = attackBody;
                attack.shadowSheet = attackShadow;
                attack.frameSeconds = 0.025f;
                attack.loop = false;   // one-shot: play() resets to frame 0, then holds the last frame
                attack.frames = gridFrames(attackBody, kSpriteFrameSize);
                anim.add("attack" + std::to_string(d), attack);
            }
        }
    }
    return anim;
}

void Game::ensureAgentVisuals()
{
    // Keep one animator + facing + weapon per agent, created lazily as agents appear.
    while (animators_.size() < world_.agents.size()) {
        animators_.push_back(makeCharacterAnimator(Weapon::Unarmed));
        facing_.push_back(8);   // default facing = Down/south (180 degrees)
        weapons_.push_back(Weapon::Unarmed);
        attacking_.push_back(false);
    }
}

void Game::updateAnimations(float dt)
{
    ensureAgentVisuals();
    for (size_t i = 0; i < world_.agents.size(); ++i) {
        // A one-shot attack owns the animation until it plays out; don't let
        // the usual idle/walk motion logic below re-pick a state mid-swing.
        if (attacking_[i]) {
            animators_[i].update(dt);
            if (animators_[i].finished()) {
                attacking_[i] = false;
            }
            else {
                continue;
            }
        }

        const Agent& a = world_.agents[i];
        float speed = a.velocity.length();

        std::string motion;
        if (speed < kMovingSpeed) {
            motion = "idle";           // keep the last facing while stopped
        }
        else {
            motion = "walk";
            // Face the way we move, in screen space (project velocity to iso).
            facing_[i] = dirFromScreenVec(a.velocity.x - a.velocity.y,
                (a.velocity.x + a.velocity.y) * 0.5f);
        }
        animators_[i].play(motion + std::to_string(facing_[i]));
        animators_[i].update(dt);
    }
}

void Game::cycleWeapon()
{
    ensureAgentVisuals();
    if (world_.agents.empty() || selectedAgentIndex_ >= world_.agents.size()) {
        return;
    }
    size_t i = selectedAgentIndex_;

    // EXTEND: this switch is the cycle order (Unarmed -> Sword -> Bow -> ...);
    // add a case here for a new Weapon (see the enum in Game.hpp).
    Weapon next;
    switch (weapons_[i]) {
    case Weapon::Unarmed: next = Weapon::Sword;   break;
    case Weapon::Sword:   next = Weapon::Bow;     break;
    default:              next = Weapon::Unarmed; break;
    }
    weapons_[i] = next;
    animators_[i] = makeCharacterAnimator(next);   // rebuild against the new weapon's sheets
    attacking_[i] = false;
}

void Game::triggerAttack()
{
    ensureAgentVisuals();
    if (world_.agents.empty() || selectedAgentIndex_ >= world_.agents.size()) {
        return;
    }
    size_t i = selectedAgentIndex_;

    if (!weaponHasAttack(weapons_[i]) || attacking_[i]) {
        return;   // unarmed has no attack sheet; don't restart mid-swing
    }
    std::string name = "attack" + std::to_string(facing_[i]);
    if (!animators_[i].has(name)) {
        return;
    }
    animators_[i].play(name);
    attacking_[i] = true;
}

void Game::cycleSelectedAgent(int direction)
{
    if (world_.agents.empty()) {
        return;
    }
    int n = (int)world_.agents.size();
    int idx = ((int)selectedAgentIndex_ + direction) % n;
    if (idx < 0) {
        idx += n;
    }
    selectedAgentIndex_ = (size_t)idx;
}

// WATCH OUT: worldToScreen and screenToWorld below must stay exact inverses
// of each other (every on-screen thing - ground, agents, mouse-picking - goes
// through one or the other). If you change the maths in one, mirror it in
// the other, or clicking a tile stops matching what's drawn there.
void Game::worldToScreen(const Vector2& world, int& screenX, int& screenY) const
{
    point2DT p;
    p.x = world.x * iso_->zoomLevel + iso_->scrollX;
    p.y = world.y * iso_->zoomLevel + iso_->scrollY;
    isoEngineConvert2dToIso(&p);
    screenX = (int)p.x;
    screenY = (int)p.y;
}

Vector2 Game::screenToWorld(int screenX, int screenY) const
{
    // Inverse of worldToScreen: run the camera's scroll offset through the
    // iso->2D inverse to find which world point currently sits under the
    // given screen pixel.
    point2DT camOffset;
    camOffset.x = iso_->scrollX;
    camOffset.y = iso_->scrollY;
    isoEngineConvert2dToIso(&camOffset);

    point2DT centered;
    centered.x = (float)screenX - camOffset.x;
    centered.y = (float)screenY - camOffset.y;
    isoEngineConvertIsoTo2D(&centered);

    return Vector2(centered.x / iso_->zoomLevel, centered.y / iso_->zoomLevel);
}

Vector2 Game::screenCenterWorldPos() const
{
    return screenToWorld((int)(WINDOW_WIDTH * 0.5f), (int)(WINDOW_HEIGHT * 0.5f));
}

void Game::centerCameraOn(const Vector2& worldPos)
{
    point2DT p;
    p.x = worldPos.x;
    p.y = worldPos.y;
    isoEngineCenterMap(iso_, &p, NULL);
}

point2DT Game::mapScrollForCenterOn(const Vector2& worldPos) const
{
    // Same formula isoEngineCenterMap uses (iso/isoEngine.cpp), minus the
    // GAME_MODE_OBJECT_FOCUS branch we never use, and without touching iso_.
    point2DT p;
    p.x = worldPos.x;
    p.y = worldPos.y;
    isoEngineConvert2dToIso(&p);

    float zoom = iso_->zoomLevel;
    float offsetX = WINDOW_WIDTH / zoom * 0.5f;
    float offsetY = WINDOW_HEIGHT / zoom * 0.5f;

    point2DT scroll;
    scroll.x = std::floor(p.x * zoom) * 0.5f - offsetX * zoom * 0.5f;
    scroll.y = -std::floor(p.y * zoom) + offsetY * zoom;
    return scroll;
}

void Game::clampCameraToMap()
{
    // Bound mapScroll2Dpos itself (the same continuous accumulator WASD and
    // edge-scroll both add to) instead of snapping to a tile after the fact:
    // snapping post-hoc fought edge-scroll every single frame the mouse sat
    // on a screen edge - it kept re-pushing past the limit and getting
    // yanked back, which is what showed up as camera "flicker".
    //
    // mapScrollForCenterOn maps a world point through a 45-degree rotation,
    // so the allowed tile rectangle isn't an axis-aligned box in scroll
    // space - bound it using all 4 corners, not just 2 opposite ones.
    const int margin = 4;   // tiles of "overscroll" allowed past the edge
    int xs[2] = { -margin, world_.widthTiles - 1 + margin };
    int ys[2] = { -margin, world_.heightTiles - 1 + margin };

    float loX = 0.0f, hiX = 0.0f, loY = 0.0f, hiY = 0.0f;
    bool first = true;
    for (int xi : xs) {
        for (int yi : ys) {
            point2DT s = mapScrollForCenterOn(world_.tileCenter(xi, yi));
            if (first) {
                loX = hiX = s.x;
                loY = hiY = s.y;
                first = false;
            }
            else {
                loX = std::min(loX, s.x); hiX = std::max(hiX, s.x);
                loY = std::min(loY, s.y); hiY = std::max(hiY, s.y);
            }
        }
    }

    float clampedX = std::max(loX, std::min(hiX, iso_->mapScroll2Dpos.x));
    float clampedY = std::max(loY, std::min(hiY, iso_->mapScroll2Dpos.y));

    if (clampedX != iso_->mapScroll2Dpos.x || clampedY != iso_->mapScroll2Dpos.y) {
        iso_->mapScroll2Dpos.x = clampedX;
        iso_->mapScroll2Dpos.y = clampedY;
        isoEngineConvertCartesianCameraToIsometric(iso_, &iso_->mapScroll2Dpos);
    }
}

void Game::updateMouseTarget()
{
    // Uses the same screenToWorld() transform the ground/grid/agents/objects
    // are drawn with, so the picked tile always matches what's on screen.
    if (world_.agents.empty() || selectedAgentIndex_ >= world_.agents.size()) {
        return;
    }

    int mouseX, mouseY;
    SDL_GetMouseState(&mouseX, &mouseY);
    Vector2 worldPos = screenToWorld(mouseX, mouseY);

    int tileX, tileY;
    world_.worldToTile(worldPos, tileX, tileY);
    if (world_.inBounds(tileX, tileY)) {
        // [Tarea 4] Control del punto de llegada de TODO el ejercito: cada soldado
        // recibe su hueco en un bloque cuadrado alrededor de la casilla del raton.
        // Huecos a una casilla de distancia, para que no se peleen por el mismo
        // punto. Si un hueco cae en una casilla bloqueada, se mueve a la libre
        // mas cercana (asi no se amontonan).
        // [AA3 T3] Los caminos solo se recalculan si cambia la casilla clicada
        // (mantener el boton pulsado llama a esta funcion cada frame).
        // [AA3 T4] Solo el equipo azul entra en la formacion: los rojos patrullan.
        const bool newGoal = !hasClickTile_ || lastClickTile_ != TileCoord(tileX, tileY);
        Vector2 centre = world_.tileCenter(tileX, tileY);
        int n = 0;
        for (const Agent& a : world_.agents) if (a.recruited && a.team == Team::Blue) ++n;
        int cols = (int)std::ceil(std::sqrt((float)n));
        int rows = (n + cols - 1) / cols;
        float spacing = (float)world_.tileSize;
        int k = 0;   // indice de hueco entre los reclutados
        for (size_t i = 0; i < world_.agents.size(); ++i) {
            if (!world_.agents[i].recruited || world_.agents[i].team != Team::Blue) continue;
            Vector2 slot = centre + Vector2(((k % cols) - (cols - 1) * 0.5f) * spacing,
                ((k / cols) - (rows - 1) * 0.5f) * spacing);
            ++k;
            int sx, sy;
            world_.worldToTile(slot, sx, sy);
            for (int r = 1; r <= 3 && !world_.isWalkable(sx, sy); ++r) {
                for (int dy = -r; dy <= r && !world_.isWalkable(sx, sy); ++dy) {
                    for (int dx = -r; dx <= r; ++dx) {
                        if (world_.isWalkable(sx + dx, sy + dy)) {
                            sx += dx;
                            sy += dy;
                            break;
                        }
                    }
                }
            }
            slot = world_.isWalkable(sx, sy) ? world_.tileCenter(sx, sy) : centre;
            world_.agents[i].target = slot;
            world_.agents[i].hasTarget = true;
        }
        if (newGoal) {
            lastClickTile_ = TileCoord(tileX, tileY);
            hasClickTile_ = true;
            startTour();   // [AA3 T2] antes de planificar los caminos
            replanArmy("objetivo cambiado");   // [AA3 T4] trigger 4
        }
    }
}

// [AA3 T1] Planifica desde el lider (agents[0]) hasta la casilla bajo el raton.
void Game::planPathToMouse()
{
    if (world_.agents.empty()) {
        return;
    }
    int mouseX, mouseY;
    SDL_GetMouseState(&mouseX, &mouseY);
    Vector2 worldPos = screenToWorld(mouseX, mouseY);
    if (worldPos.x < 0.0f || worldPos.y < 0.0f) {
        return;   // worldToTile trunca hacia cero: evita que -0.3 cuente como casilla 0
    }
    int goalX, goalY, startX, startY;
    world_.worldToTile(worldPos, goalX, goalY);
    world_.worldToTile(world_.agents[0].position, startX, startY);
    if (!world_.isWalkable(goalX, goalY)) {
        Logger::Instance()->writeToLog("[AA3] destino no caminable, ignorado", "runlog.txt");
        return;
    }
    if (tspMode_ != TspMode::Off) {
        planTour(TileCoord(startX, startY), TileCoord(goalX, goalY));
    }
    else {
        tourPath_.clear();
        tourFlagOrder_.clear();
        runPlan(TileCoord(startX, startY), TileCoord(goalX, goalY));
    }
}

void Game::runPlan(TileCoord start, TileCoord goal)
{
    PathOptions options;
    options.recordExploration = true;   // para pintar el orden de exploracion
    options.extraCost = tacticalOptions().extraCost;   // [AA3 T4] vacio si tactico off
    lastPath_ = findPath(world_, pathAlgorithm_, start, goal, options);
    planStart_ = start;
    planGoal_ = goal;
    hasPlan_ = true;
    if (!tactical_) paintExploration(lastPath_);   // [AA3 T4] en tactico F1 muestra a los enemigos

    char buf[256];
    std::snprintf(buf, sizeof(buf),
        "[AA3] %s (%d,%d)->(%d,%d): %s | coste %.2f | nodos %d | %.1f us",
        algorithmName(pathAlgorithm_), start.x, start.y, goal.x, goal.y,
        lastPath_.found ? "camino encontrado" : "SIN camino",
        lastPath_.cost, lastPath_.nodesExplored, lastPath_.timeUs);
    Logger::Instance()->writeToLog(buf, "runlog.txt");
    std::printf("%s\n", buf);
}

void Game::setAlgorithm(PathAlgorithm a)
{
    pathAlgorithm_ = a;
    planArmyPaths();   // [AA3 T3] el ejercito recalcula sus caminos con el nuevo algoritmo
    if (hasPlan_) {
        runPlan(planStart_, planGoal_);   // misma pareja, otro algoritmo
    }
    else {
        Logger::Instance()->writeToLog(std::string("[AA3] algoritmo: ") + algorithmName(a), "runlog.txt");
    }
}

// Mapa de influencia del lider: explorados en (0.15 .. 1] segun el orden
// (el primero expandido es el mas intenso) y el camino final en -1 (azul).
void Game::paintExploration(const PathResult& result)
{
    if (world_.agents.empty()) {
        return;
    }
    Agent& leader = world_.agents[0];
    leader.initInfluence(world_);   // pone todo a 0

    const int n = (int)result.explorationOrder.size();
    for (int i = 0; i < n; ++i) {
        float v = 1.0f - 0.85f * (float)i / (float)std::max(1, n - 1);
        leader.setInfluence(result.explorationOrder[i].x, result.explorationOrder[i].y, v);
    }
    for (const TileCoord& t : result.path) {
        leader.setInfluence(t.x, t.y, -1.0f);
    }
}

// [AA3 T3] Camino desde la casilla del agente hasta su hueco de la formacion (agent.target),
// calculado con el algoritmo seleccionado (teclas 1-4).
// Sin camino (seguimiento apagado o destino inalcanzable) el agente queda como en la AA1.
// [AA3 T4] Con el modo tactico, el coste de cada casilla incluye la influencia enemiga.
void Game::planAgentPath(Agent& agent)
{
    agent.clearPath();
    if (!followPath_ || !agent.hasTarget) {
        return;
    }
    int ax, ay, tx, ty;
    world_.worldToTile(agent.position, ax, ay);
    world_.worldToTile(agent.target, tx, ty);
    // [AA3 T2] Paradas: banderas pendientes (en orden) y al final su hueco.
    std::vector<TileCoord> stops = pendingFlags_;
    stops.push_back(TileCoord(tx, ty));
    TileCoord from(ax, ay);
    const PathOptions options = tacticalOptions();
    std::vector<Vector2> waypoints;
    for (const TileCoord& to : stops) {
        PathResult r = findPath(world_, pathAlgorithm_, from, to, options);
        if (!r.found) {
            return;
        }
        // el primer punto de cada tramo repite el ultimo del anterior
        for (size_t i = waypoints.empty() ? 0 : 1; i < r.path.size(); ++i) {
            waypoints.push_back(world_.tileCenter(r.path[i].x, r.path[i].y));
        }
        from = to;
    }
    agent.setPath(waypoints);
}

// [AA3 T2] Calcula el orden de las banderas desde el lider hasta su destino,
// con el metodo elegido con T. Con T en off no hay banderas pendientes.
void Game::startTour()
{
    pendingFlags_.clear();
    tourPath_.clear();
    tourFlagOrder_.clear();
    if (tspMode_ == TspMode::Off || flags_.empty() || world_.agents.empty()) {
        return;
    }
    const Agent& leader = world_.agents[0];
    int sx, sy, gx, gy;
    world_.worldToTile(leader.position, sx, sy);
    world_.worldToTile(leader.target, gx, gy);

    TspProblem problem;
    problem.start = TileCoord(sx, sy);
    problem.goal = TileCoord(gx, gy);
    problem.flags = flags_;

    DistanceMatrix matrix = buildDistanceMatrix(world_, problem);
    TspResult r = (tspMode_ == TspMode::BruteForce) ? solveBruteForce(matrix, problem.K())
        : solveNearestNeighbour(matrix, problem.K());
    if (!matrix.allReachable || !r.valid) {
        Logger::Instance()->writeToLog("[AA3] TSP: sin ruta por las banderas", "runlog.txt");
        return;
    }
    for (int f : r.order) {
        pendingFlags_.push_back(flags_[f]);
    }
    tourFlagOrder_ = r.order;
    tourPath_ = buildTourPath(world_, problem, r.order);
}

// [AA3 T2] La bandera se da por visitada cuando el lider pasa a menos de 1.5 casillas.
// Asi al replanificar no se vuelve atras.
void Game::updateTourProgress()
{
    if (pendingFlags_.empty() || world_.agents.empty()) {
        return;
    }
    const TileCoord f = pendingFlags_.front();
    if (distance(world_.agents[0].position, world_.tileCenter(f.x, f.y)) < 1.5f * world_.tileSize) {
        pendingFlags_.erase(pendingFlags_.begin());
    }
}

// [AA3 T4] Solo el equipo azul (los rojos tienen sus propios caminos de patrulla).
void Game::planArmyPaths()
{
    timeSinceReplan_ = 0.0f;
    for (Agent& a : world_.agents) {
        if (a.recruited && a.team == Team::Blue && a.hasTarget) {
            planAgentPath(a);
        }
    }
}

// [AA3 T4] Influencia de los enemigos en el mapa del lider: 1 en su posicion,
// decreciendo linealmente hasta 0 a influenceRadius_ casillas. Con varios
// enemigos se queda el maximo en cada casilla.
void Game::updateInfluence()
{
    if (world_.agents.empty()) return;
    Agent& leader = world_.agents[0];
    leader.initInfluence(world_);   // todo a 0
    const float tile = (float)world_.tileSize;
    const int   r = (int)std::ceil(influenceRadius_);
    for (const Agent& e : world_.agents) {
        if (e.team != Team::Red) continue;
        int ex, ey;
        world_.worldToTile(e.position, ex, ey);
        for (int y = ey - r; y <= ey + r; ++y) {
            for (int x = ex - r; x <= ex + r; ++x) {
                if (!world_.inBounds(x, y)) continue;
                float d = distance(world_.tileCenter(x, y), e.position) / tile;
                float v = 1.0f - d / influenceRadius_;
                if (v > leader.influenceAt(x, y)) leader.setInfluence(x, y, v);
            }
        }
    }
}

// [AA3 T4] A* tactico: coste de entrar en una casilla = 1 + w * influencia
// (PathOptions ya multiplica por (1 + extraCost)). Con w = 0 o tactico off = tarea 1.
PathOptions Game::tacticalOptions() const
{
    PathOptions o;
    if (tactical_ && tacticalW_ > 0.0f && !world_.agents.empty()) {
        const Agent* leader = &world_.agents[0];
        const float  w = tacticalW_;
        o.extraCost = [leader, w](int x, int y) {
            return w * std::max(0.0f, leader->influenceAt(x, y));
            };
    }
    return o;
}

void Game::replanArmy(const char* reason)
{
    planArmyPaths();   // pone timeSinceReplan_ a 0
    ++replanCount_;
    char buf[160];
    std::snprintf(buf, sizeof(buf), "[AA3 T4] REPLAN #%d: %s (w=%.0f)", replanCount_, reason, tacticalW_);
    Logger::Instance()->writeToLog(buf, "runlog.txt");
    std::printf("%s\n", buf);
}

// [AA3 T4] Triggers: (1) tramo cercano con demasiada influencia, (2) un enemigo
// encima del camino que queda, (3) temporizador. El 4o, "objetivo cambiado",
// esta en updateMouseTarget.
void Game::updateReplanning(float dt)
{
    timeSinceReplan_ += dt;
    if (!tactical_ || !hasClickTile_ || world_.agents.empty()) return;
    const Agent& leader = world_.agents[0];
    if (!leader.followingPath()) return;

    const float  tile = (float)world_.tileSize;
    const size_t n = leader.path.size();
    const char* reason = nullptr;

    if (timeSinceReplan_ >= kReplanCooldown) {
        // 1) tramo cercano peligroso
        size_t endNear = std::min(n, leader.pathIndex + kNearWaypoints);
        for (size_t i = leader.pathIndex; i < endNear && !reason; ++i) {
            int tx, ty;
            world_.worldToTile(leader.path[i], tx, ty);
            if (leader.influenceAt(tx, ty) > kDangerInfluence) {
                reason = "tramo cercano con demasiada influencia";
            }
        }
        // 2) enemigo en medio del camino (en cualquier punto del tramo restante)
        for (const Agent& e : world_.agents) {
            if (reason) break;
            if (e.team != Team::Red) continue;
            for (size_t i = leader.pathIndex; i < n; ++i) {
                if (distance(e.position, leader.path[i]) < kBlockRadius * tile) {
                    reason = "enemigo en medio del camino";
                    break;
                }
            }
        }
    }
    // 3) temporizador
    if (!reason && timeSinceReplan_ >= kReplanPeriod) {
        reason = "temporizador";
    }
    if (reason) replanArmy(reason);
}

// Camino que le queda a cada soldado: de su posicion al waypoint actual y hasta el final.
void Game::drawAgentPaths()
{
    const SDL_Color pathColor = { 0xff, 0xa0, 0x00, 0xff };
    for (const Agent& a : world_.agents) {
        if (!a.recruited || !a.followingPath()) {
            continue;
        }
        int px, py;
        worldToScreen(a.position, px, py);
        for (size_t i = a.pathIndex; i < a.path.size(); ++i) {
            int qx, qy;
            worldToScreen(a.path[i], qx, qy);
            DebugDraw::line(px, py, qx, qy, pathColor);
            px = qx;
            py = qy;
        }
    }
}

// [AA3 T2] Origen -> todas las banderas (orden del viajante) -> destino.
void Game::planTour(TileCoord start, TileCoord goal)
{
    if (flags_.empty()) {
        Logger::Instance()->writeToLog("[AA3] este mapa no tiene banderas (carga aa3_flags con la tecla 8)", "runlog.txt");
        return;
    }
    TspProblem problem;
    problem.start = start;
    problem.goal = goal;
    problem.flags = flags_;
    const int K = problem.K();

    DistanceMatrix matrix = buildDistanceMatrix(world_, problem);
    if (!matrix.allReachable) {
        Logger::Instance()->writeToLog("[AA3] TSP: alguna bandera o el destino no es alcanzable", "runlog.txt");
        return;
    }
    TspResult r = (tspMode_ == TspMode::BruteForce) ? solveBruteForce(matrix, K)
        : solveNearestNeighbour(matrix, K);
    if (!r.valid) {
        Logger::Instance()->writeToLog("[AA3] TSP: sin solucion (con fuerza bruta K <= 12)", "runlog.txt");
        return;
    }

    float cost = 0.0f;
    tourPath_ = buildTourPath(world_, problem, r.order, &cost);
    tourFlagOrder_ = r.order;
    hasPlan_ = false;            // el plan simple anterior ya no se muestra
    lastPath_ = PathResult();

    // Mapa de influencia del lider: ruta en -1 (azul), banderas en +1 (naranja).
    if (!world_.agents.empty()) {
        Agent& leader = world_.agents[0];
        leader.initInfluence(world_);
        for (const TileCoord& t : tourPath_) leader.setInfluence(t.x, t.y, -1.0f);
        for (const TileCoord& f : flags_)    leader.setInfluence(f.x, f.y, 1.0f);
    }

    std::ostringstream order;
    for (size_t i = 0; i < r.order.size(); ++i) {
        order << (i ? " -> " : "") << r.order[i] + 1;   // banderas numeradas desde 1
    }
    char buf[256];
    std::snprintf(buf, sizeof(buf),
        "[AA3] TSP %s | K=%d | coste %.2f | matriz %.1f us (%d A*) | resolucion %.1f us | rutas evaluadas %lld | orden: ",
        tspModeName(tspMode_), K, cost, matrix.timeUs, matrix.searches, r.timeUs, r.evaluated);
    std::string msg = std::string(buf) + order.str();
    Logger::Instance()->writeToLog(msg, "runlog.txt");
    std::printf("%s\n", msg.c_str());
}

// Ruta en cian. Cada bandera lleva tantos rombos amarillos anidados como su
// posicion en el orden de visita (1 rombo = la primera, 2 = la segunda...).
void Game::drawTourOverlay()
{
    if (tourPath_.size() < 2) {
        return;
    }
    const SDL_Color pathColor = { 0x00, 0xe0, 0xff, 0xff };
    const SDL_Color flagColor = { 0xff, 0xff, 0x00, 0xff };
    for (size_t i = 0; i + 1 < tourPath_.size(); ++i) {
        int ax, ay, bx, by;
        worldToScreen(world_.tileCenter(tourPath_[i].x, tourPath_[i].y), ax, ay);
        worldToScreen(world_.tileCenter(tourPath_[i + 1].x, tourPath_[i + 1].y), bx, by);
        DebugDraw::line(ax, ay, bx, by, pathColor);
    }
    for (size_t rank = 0; rank < tourFlagOrder_.size(); ++rank) {
        const TileCoord& f = flags_[tourFlagOrder_[rank]];
        int sx, sy;
        worldToScreen(world_.tileCenter(f.x, f.y), sx, sy);
        for (size_t k = 0; k <= rank; ++k) {
            DebugDraw::marker(sx, sy, (int)((6 + 4 * k) * iso_->zoomLevel), flagColor);
        }
    }
}

// [AA3 T2] Tecla N: tiempo y calidad del viajante segun K (bloquea unos segundos).
void Game::runTspBenchmark()
{
    std::string name = currentMapPath_;
    std::string::size_type slash = name.find_last_of("/\\");
    if (slash != std::string::npos) name = name.substr(slash + 1);
    std::string::size_type dot = name.find_last_of('.');
    if (dot != std::string::npos) name = name.substr(0, dot);

    Logger::Instance()->writeToLog("[AA3] benchmark TSP en curso (el juego se queda quieto unos segundos)...", "runlog.txt");
    std::string table = runTspScalingBenchmark(world_, name);
    std::printf("%s\n", table.c_str());
    Logger::Instance()->writeToLog("[AA3] benchmark TSP terminado: logs/tsp_" + name + ".md", "runlog.txt");
}

// [AA3 T1] Tecla B: benchmark de los 4 algoritmos sobre el mapa cargado.
void Game::runBenchmark()
{
    // Nombre del mapa = nombre del archivo sin carpeta ni extension.
    std::string name = currentMapPath_;
    std::string::size_type slash = name.find_last_of("/\\");
    if (slash != std::string::npos) name = name.substr(slash + 1);
    std::string::size_type dot = name.find_last_of('.');
    if (dot != std::string::npos) name = name.substr(0, dot);

    Logger::Instance()->writeToLog("[AA3] benchmark en curso: " + name, "runlog.txt");
    std::string table = runPathfindingBenchmark(world_, name);
    std::printf("%s\n", table.c_str());
    Logger::Instance()->writeToLog("[AA3] benchmark terminado: logs/benchmark_" + name + ".md", "runlog.txt");
}

void Game::processInput()
{
    // EXTEND: new keybinding? Add an `else if` below matching the pattern
    // (SDL_KEYUP + scancode for a one-shot press; see update() for the
    // held-key/continuous style instead, e.g. WASD camera scroll).
    SDL_Event event;
    while (SDL_PollEvent(&event)) {
        if (event.type == SDL_QUIT) {
            running_ = false;
        }
        else if ((event.type == SDL_KEYDOWN || event.type == SDL_KEYUP) &&
            event.key.keysym.scancode == SDL_SCANCODE_ESCAPE) {
            // Deliberately both halves of the keypress: quitting shouldn't
            // depend on the window happening to hold focus for the whole of
            // it. (Alt+F4 and the window's close box arrive as SDL_QUIT.)
            running_ = false;
        }
        else if (event.type == SDL_KEYUP && event.key.keysym.scancode == SDL_SCANCODE_F11) {
            // Escape hatch: if fullscreen looks wrong on this machine's
            // screen, drop to a window (and back) without rebuilding. Start
            // the program with --windowed to boot straight into windowed.
            Renderer::Instance()->toggleFullscreen();
        }
        else if (event.type == SDL_WINDOWEVENT &&
            (event.window.event == SDL_WINDOWEVENT_SIZE_CHANGED ||
                event.window.event == SDL_WINDOWEVENT_RESIZED)) {
            // WINDOW_WIDTH/HEIGHT are the screen size the camera maths uses,
            // so they have to follow the window - see renderer.hpp.
            Renderer::Instance()->refreshWindowSize();
        }
        else if (event.type == SDL_KEYUP &&
            (event.key.keysym.scancode == SDL_SCANCODE_F1 || event.key.keysym.scancode == SDL_SCANCODE_I)) {
            // I is a second binding alongside F1 - on plenty of laptops F1 is
            // a media/brightness key by default (needs Fn+F1 for the actual
            // F1 keycode) and silently does nothing otherwise, so debug mode
            // shouldn't be reachable only through it.
            debugMode_ = !debugMode_;
        }
        else if (event.type == SDL_KEYUP && event.key.keysym.scancode == SDL_SCANCODE_G) {
            showGrid_ = !showGrid_;
        }
        else if (event.type == SDL_KEYUP && event.key.keysym.scancode == SDL_SCANCODE_TAB) {
            cycleWeapon();
        }
        else if (event.type == SDL_KEYUP && event.key.keysym.scancode == SDL_SCANCODE_SPACE) {
            triggerAttack();
        }
        else if (event.type == SDL_KEYUP && event.key.keysym.scancode == SDL_SCANCODE_LEFT) {
            // Selects which agent Click sets the target of, and (F1) whose
            // influence map is shown - works regardless of debug mode; only
            // the on-screen "which one is selected" marker needs F1.
            cycleSelectedAgent(-1);
        }
        else if (event.type == SDL_KEYUP && event.key.keysym.scancode == SDL_SCANCODE_RIGHT) {
            cycleSelectedAgent(1);
        }
        else if (event.type == SDL_MOUSEWHEEL) {
            // Zoom around the screen centre, not whatever tile the mouse
            // happens to be over (that could be anywhere, including past the
            // map edge right after edge-scrolling, landing you in empty space).
            Vector2 centerWorld = screenCenterWorldPos();
            point2DT center;
            center.x = centerWorld.x;
            center.y = centerWorld.y;
            iso_->tilePos = center;   // isoEngineZoomIn/Out re-centre on this
            if (event.wheel.y > 0) {
                isoEngineZoomIn(iso_);
            }
            else if (event.wheel.y < 0) {
                isoEngineZoomOut(iso_);
            }
        }
        else if (event.type == SDL_KEYUP && event.key.keysym.scancode == SDL_SCANCODE_1) {
            setAlgorithm(PathAlgorithm::BFS);
        }
        else if (event.type == SDL_KEYUP && event.key.keysym.scancode == SDL_SCANCODE_2) {
            setAlgorithm(PathAlgorithm::Dijkstra);
        }
        else if (event.type == SDL_KEYUP && event.key.keysym.scancode == SDL_SCANCODE_3) {
            setAlgorithm(PathAlgorithm::Greedy);
        }
        else if (event.type == SDL_KEYUP && event.key.keysym.scancode == SDL_SCANCODE_4) {
            setAlgorithm(PathAlgorithm::AStar);
        }
        else if (event.type == SDL_KEYUP && event.key.keysym.scancode == SDL_SCANCODE_5) {
            loadMap("data/maps/aa3_open.map");
        }
        else if (event.type == SDL_KEYUP && event.key.keysym.scancode == SDL_SCANCODE_6) {
            loadMap("data/maps/aa3_maze.map");
        }
        else if (event.type == SDL_KEYUP && event.key.keysym.scancode == SDL_SCANCODE_7) {
            loadMap("data/maps/aa3_utrap.map");
        }
        else if (event.type == SDL_KEYUP && event.key.keysym.scancode == SDL_SCANCODE_8) {
            loadMap("data/maps/aa3_flags.map");
        }
        else if (event.type == SDL_KEYUP && event.key.keysym.scancode == SDL_SCANCODE_T) {
            // Off -> vecino mas cercano -> fuerza bruta -> Off
            if (tspMode_ == TspMode::Off)                   tspMode_ = TspMode::NearestNeighbour;
            else if (tspMode_ == TspMode::NearestNeighbour) tspMode_ = TspMode::BruteForce;
            else                                            tspMode_ = TspMode::Off;
            Logger::Instance()->writeToLog(std::string("[AA3] modo TSP: ") + tspModeName(tspMode_), "runlog.txt");
            std::printf("[AA3] modo TSP: %s\n", tspModeName(tspMode_));
            if (hasClickTile_) {   // aplica el modo al destino actual
                startTour();
                replanArmy("modo TSP cambiado");
            }
        }
        else if (event.type == SDL_KEYUP && event.key.keysym.scancode == SDL_SCANCODE_F) {
            // [AA3 T3] Seguimiento de camino on/off: off = AA1 (se encalla en la U).
            followPath_ = !followPath_;
            planArmyPaths();   // con off borra los caminos; con on los calcula hacia el destino actual
            const char* msg = followPath_ ? "[AA3] seguimiento de camino: ON (A*)"
                : "[AA3] seguimiento de camino: OFF (Seek en linea recta, como la AA1)";
            Logger::Instance()->writeToLog(msg, "runlog.txt");
            std::printf("%s\n", msg);
        }
        else if (event.type == SDL_KEYUP && event.key.keysym.scancode == SDL_SCANCODE_M) {
            // [AA3 T4] Modo tactico on/off.
            tactical_ = !tactical_;
            if (!world_.agents.empty()) {
                if (tactical_) updateInfluence();
                else           world_.agents[0].initInfluence(world_);
            }
            replanArmy(tactical_ ? "modo tactico ON" : "modo tactico OFF");
        }
        else if (event.type == SDL_KEYUP && event.key.keysym.scancode == SDL_SCANCODE_UP) {
            // [AA3 T4] Sube w (0..30).
            tacticalW_ = std::min(30.0f, tacticalW_ + 1.0f);
            replanArmy("w subida");
        }
        else if (event.type == SDL_KEYUP && event.key.keysym.scancode == SDL_SCANCODE_DOWN) {
            // [AA3 T4] Baja w (0..30).
            tacticalW_ = std::max(0.0f, tacticalW_ - 1.0f);
            replanArmy("w bajada");
        }
        else if (event.type == SDL_KEYUP && event.key.keysym.scancode == SDL_SCANCODE_N) {
            runTspBenchmark();
        }
        else if (event.type == SDL_KEYUP && event.key.keysym.scancode == SDL_SCANCODE_B) {
            runBenchmark();
        }
        else if (event.type == SDL_MOUSEBUTTONDOWN && event.button.button == SDL_BUTTON_RIGHT) {
            planPathToMouse();
        }
        else if (event.type == SDL_MOUSEBUTTONDOWN && event.button.button == SDL_BUTTON_LEFT) {
            // Set the steering target on click, not continuously on hover.
            // (updateMouseTarget reads the mouse position itself, fresh.)
            updateMouseTarget();
        }
    }
}

void Game::update(float dt)
{
    float step = iso_->mapScrollSpeed * dt;

    // Camera scrolling: WASD. (Arrow keys are Left/Right = cycle selected
    // agent, see processInput - Up/Down now change the tactical weight w.)
    const Uint8* keys = SDL_GetKeyboardState(NULL);
    Vector2 scroll(0.0f, 0.0f);
    if (keys[SDL_SCANCODE_W]) scroll.y += step;
    if (keys[SDL_SCANCODE_S]) scroll.y -= step;
    if (keys[SDL_SCANCODE_A]) scroll.x -= step;
    if (keys[SDL_SCANCODE_D]) scroll.x += step;
    if (scroll.x != 0.0f || scroll.y != 0.0f) {
        iso_->mapScroll2Dpos.x += scroll.x;
        iso_->mapScroll2Dpos.y += scroll.y;
        isoEngineConvertCartesianCameraToIsometric(iso_, &iso_->mapScroll2Dpos);
    }

    // Mouse: resolve position and edge-scroll (the steering target itself is
    // only set on click; see processInput).
    isoEngineUpdateMousePos(iso_);
    if (iso_->gameMode == GAME_MODE_OVERVIEW) {
        isoEngineScrollMapWithMouse(iso_);
    }

    // Keep the camera from panning far enough that the map scrolls off-screen.
    clampCameraToMap();

    // [Tarea 4] Manteniendo el clic izquierdo, el ejercito sigue al puntero.
    if (SDL_GetMouseState(NULL, NULL) & SDL_BUTTON(SDL_BUTTON_LEFT)) {
        updateMouseTarget();
    }

    // [AA3 T4] Rojos: eligen su siguiente punto y planifican con A*.
    updatePatrols(world_);
    // [AA3 T4] El lider recalcula la influencia de los enemigos cada frame.
    if (tactical_) updateInfluence();
    // [AA3 T4] Triggers de replanificacion.
    updateTourProgress();   // [AA3 T2]
    updateReplanning(dt);

    // Advance the AI, then sync each agent's animation to its motion.
    world_.update(dt);
    updateAnimations(dt);
}

void Game::render()
{
    SDL_Renderer* r = Renderer::Instance()->getRenderer();
    SDL_SetRenderDrawColor(r, 0x3b, 0x3b, 0x3b, 0x00);
    SDL_RenderClear(r);

    // Flat ground first: code-drawn (no texture), windowed to the visible
    // tiles, so it scales with World::tileSize automatically.
    drawGround();

    // Influence-map overlay (F1): tint each tile by the selected agent's own
    // influenceAt (Left/Right cycles which agent, when there's more than
    // one), right on top of the ground so objects/agents still draw
    // normally above it.
    if (debugMode_ && !world_.agents.empty()) {
        if (selectedAgentIndex_ >= world_.agents.size()) {
            selectedAgentIndex_ = 0;
        }
        const Agent& inspected = world_.agents[selectedAgentIndex_];
        float halfW = world_.tileSize * iso_->zoomLevel;
        float halfH = (world_.tileSize * 0.5f) * iso_->zoomLevel;
        for (int y = 0; y < world_.heightTiles; ++y) {
            for (int x = 0; x < world_.widthTiles; ++x) {
                float v = inspected.influenceAt(x, y);
                if (v == 0.0f) {
                    continue;
                }
                int sx, sy;
                worldToScreen(world_.tileCenter(x, y), sx, sy);
                float mag = std::min(std::fabs(v), 1.0f);
                SDL_Color c = (v > 0.0f)
                    ? SDL_Color{ 0xff, 0x60, 0x00, (Uint8)(mag * 160) }   // positive: warm
                : SDL_Color{ 0x00, 0x90, 0xff, (Uint8)(mag * 160) };  // negative: cool
                DebugDraw::filledDiamond(sx, sy, (int)halfW, (int)halfH, c);
            }
        }
    }

    ensureAgentVisuals();

    // Then objects + agents, back-to-front by isometric depth (world x + y).
    // The ground is flat, so this gives the same occlusion as full row
    // integration, but every sprite is always drawn (culled only by SDL against
    // the screen), so objects near the screen borders don't flicker.
    struct Drawable { float depth; int kind; size_t idx; };   // kind: 0 agent, 1 object
    std::vector<Drawable> drawList;
    drawList.reserve(world_.agents.size() + world_.objects.size());
    for (size_t i = 0; i < world_.agents.size(); ++i) {
        const Vector2& p = world_.agents[i].position;
        drawList.push_back({ p.x + p.y, 0, i });
    }
    for (size_t j = 0; j < world_.objects.size(); ++j) {
        const Vector2& p = world_.objects[j].position;
        drawList.push_back({ p.x + p.y, 1, j });
    }
    std::sort(drawList.begin(), drawList.end(),
        [](const Drawable& a, const Drawable& b) {
            if (a.depth != b.depth) return a.depth < b.depth;
            return a.kind > b.kind;   // at a tie, object first -> agent on top
        });
    for (const Drawable& d : drawList) {
        if (d.kind == 0) {
            drawAgent(d.idx);
            // [AA3 T4] Los rojos comparten sprite con el azul: dos rombos rojos sobre la cabeza.
            if (world_.agents[d.idx].team == Team::Red) {
                int sx, sy;
                worldToScreen(world_.agents[d.idx].position, sx, sy);
                const SDL_Color red = { 0xff, 0x20, 0x20, 0xff };
                int hy = sy - (int)(80 * iso_->zoomLevel);
                DebugDraw::marker(sx, hy, (int)(9 * iso_->zoomLevel), red);
                DebugDraw::marker(sx, hy, (int)(5 * iso_->zoomLevel), red);
            }
        }
        else {
            drawObject(d.idx);
        }
    }

    // Debug overlay (F1 to toggle): each agent's own steering target + a
    // line to it, and a marker on every object's logical (collision) tile
    // centre — useful for checking a sprite is actually drawn where its
    // blocked tile is.
    if (debugMode_) {
        const SDL_Color targetColor = { 0xff, 0xd2, 0x00, 0xff };
        const SDL_Color lineColor = { 0x30, 0xd0, 0x30, 0xff };
        for (const Agent& agent : world_.agents) {
            if (!agent.hasTarget) {
                continue;
            }
            int sx, sy, tx, ty;
            worldToScreen(agent.position, sx, sy);
            worldToScreen(agent.target, tx, ty);
            DebugDraw::line(sx, sy, tx, ty, lineColor);
            DebugDraw::marker(tx, ty, (int)(6 * iso_->zoomLevel), targetColor);
        }

        const SDL_Color blockColor = { 0xff, 0x20, 0x20, 0xff };
        for (const WorldObject& obj : world_.objects) {
            int sx, sy;
            worldToScreen(obj.position, sx, sy);
            DebugDraw::marker(sx, sy, (int)(5 * iso_->zoomLevel), blockColor);
        }

        // Which agent's influence map is currently shown above (only
        // meaningful, and only drawn, once there's more than one to
        // distinguish between). Left/Right arrows cycle it.
        if (world_.agents.size() > 1 && selectedAgentIndex_ < world_.agents.size()) {
            const SDL_Color selectColor = { 0x00, 0xff, 0xff, 0xff };
            int sx, sy;
            worldToScreen(world_.agents[selectedAgentIndex_].position, sx, sy);
            DebugDraw::marker(sx, sy, (int)(10 * iso_->zoomLevel), selectColor);
        }
    }

    if (debugMode_) {
        drawAgentPaths();    // [AA3 T3]
        drawTourOverlay();   // [AA3 T2]
    }

    SDL_RenderPresent(r);
}

void Game::drawGround()
{
    // Which tiles are visible: inverse-project the four screen corners into
    // world space, then bound them in tile space. This over-shoots a little
    // (the axis-aligned box around a rotated diamond), which is fine - it's
    // still a small fraction of the full map, and never under-shoots.
    Vector2 corners[4] = {
        screenToWorld(0, 0),
        screenToWorld(WINDOW_WIDTH, 0),
        screenToWorld(0, WINDOW_HEIGHT),
        screenToWorld(WINDOW_WIDTH, WINDOW_HEIGHT),
    };
    int minX, minY, maxX, maxY;
    world_.worldToTile(corners[0], minX, minY);
    maxX = minX;
    maxY = minY;
    for (int i = 1; i < 4; ++i) {
        int tx, ty;
        world_.worldToTile(corners[i], tx, ty);
        minX = std::min(minX, tx); maxX = std::max(maxX, tx);
        minY = std::min(minY, ty); maxY = std::max(maxY, ty);
    }
    const int margin = 2;   // tiles of slack so edge diamonds aren't clipped
    minX = std::max(0, minX - margin);
    minY = std::max(0, minY - margin);
    maxX = std::min(world_.widthTiles - 1, maxX + margin);
    maxY = std::min(world_.heightTiles - 1, maxY + margin);
    if (minX > maxX || minY > maxY) {
        return;
    }

    float halfW = world_.tileSize * iso_->zoomLevel;
    float halfH = world_.tileSize * 0.5f * iso_->zoomLevel;

    int totalTiles = world_.widthTiles * world_.heightTiles;
    int decalModulus = std::max(1, totalTiles / 8);   // ~8 decals, whole map

    for (int y = minY; y <= maxY; ++y) {
        for (int x = minX; x <= maxX; ++x) {
            int sx, sy;
            worldToScreen(world_.tileCenter(x, y), sx, sy);
            DebugDraw::filledDiamond(sx, sy, (int)halfW, (int)halfH, jitteredGroundColor(x, y));
            drawDecal(x, y, sx, sy, halfW, halfH, decalModulus);
        }
    }

    if (showGrid_) {
        // Dots at shared tile corners, not full grid lines - far less noise,
        // same readability - faded out with distance from the cursor.
        int mouseX, mouseY;
        SDL_GetMouseState(&mouseX, &mouseY);
        for (int y = minY; y <= maxY + 1; ++y) {
            for (int x = minX; x <= maxX + 1; ++x) {
                int sx, sy;
                worldToScreen(Vector2(x * (float)world_.tileSize, y * (float)world_.tileSize), sx, sy);
                drawGridDot(sx, sy, mouseX, mouseY);
            }
        }
    }
}

void Game::drawAgent(size_t index)
{
    int sx, sy;
    worldToScreen(world_.agents[index].position, sx, sy);

    const SDL_Rect* clip = animators_[index].clip();
    Texture* sheet = animators_[index].sheet();
    if (clip == nullptr || sheet == nullptr) {
        return;
    }
    SDL_Rect c = *clip;
    // Anchor by the feet: kSpriteAnchorX/Y is the pack's ground-contact point
    // within its fixed 180x180 frame (see the constants' comment).
    int drawX = (int)(sx - kSpriteAnchorX * iso_->zoomLevel);
    int drawY = (int)(sy - kSpriteAnchorY * iso_->zoomLevel);

    // Shadow first, body on top - both share the same frame grid/clip rect.
    Texture* shadow = animators_[index].shadowSheet();
    if (shadow != nullptr) {
        shadow->textureRenderXYClipScale(drawX, drawY, &c, iso_->zoomLevel);
    }
    sheet->textureRenderXYClipScale(drawX, drawY, &c, iso_->zoomLevel);
}

// EXTEND: this if/else if chain is the ObjectType switch (see WorldObject.hpp)
// - add a branch here for a new ObjectType, with its own anchor/draw logic.
void Game::drawObject(size_t index)
{
    const WorldObject& obj = world_.objects[index];
    float zoom = iso_->zoomLevel;

    if (obj.type == ObjectType::TilesetTile || obj.type == ObjectType::Column) {
        // Draw tile-set tiles at the tile's isometric origin (exactly like a map
        // tile), but here in the depth-sorted pass so they interleave with agents.
        if (tilesetTex_ == nullptr) {
            return;
        }
        // Anchor at the same world-space point collision/agents/trees use (the
        // tile's centre), not the ground-layer's per-tile corner formula: the
        // tileset art's ground-contact diamond sits low in its 64x80 cell (the
        // same convention flat ground tiles use), so anchoring by the corner
        // instead of the footprint's own centre drew objects about a tile-row
        // away from the tile that's actually marked blocked.
        //
        // This offset is baked into the sprite's fixed 64x80 pixel art, not
        // World::tileSize - it must NOT scale with the tile grid's size, or
        // it drifts out of alignment the moment the two diverge (e.g. this
        // sprite sheet not yet being redrawn at the new tile resolution).
        const float kSpriteFootprintHalfHeightPx = 16.0f;
        int sx, sy;
        worldToScreen(obj.position, sx, sy);
        float anchorX = 32.0f;                                   // half of the 64px-wide clip
        float anchorY = 80.0f - kSpriteFootprintHalfHeightPx;     // vertical centre of the footprint diamond
        float drawX = sx - anchorX * zoom;
        float drawY = sy - anchorY * zoom;

        if (obj.type == ObjectType::Column) {
            // A tall wall = the cube tile (index 2) stacked upward. One tile wide
            // (no side overhang) but tall enough to hide an agent behind it.
            SDL_Rect cube;
            setupRect(&cube, 2 * 64, 0, 64, 80);
            const int   levels = 2;      // wall height in cubes (tweak to taste)
            const float levelPixels = 34.0f;  // vertical spacing between stacked cubes
            for (int level = 0; level < levels; ++level) {
                tilesetTex_->textureRenderXYClipScale(
                    (int)drawX, (int)(drawY - level * levelPixels * zoom), &cube, zoom);
            }
        }
        else {
            SDL_Rect clip;
            setupRect(&clip, obj.tileIndex * 64, 0, 64, 80);
            tilesetTex_->textureRenderXYClipScale((int)drawX, (int)drawY, &clip, zoom);
        }
        return;
    }

    // Tall billboard (tree): anchor by its base.
    Texture* tex = treeTex_;
    if (tex == nullptr) {
        return;
    }
    int sx, sy;
    worldToScreen(obj.position, sx, sy);
    float anchorX = tex->width * 0.5f;
    float anchorY = tex->height - 10.0f;
    tex->textureRenderXYClipScale(
        (int)(sx - anchorX * zoom),
        (int)(sy - anchorY * zoom),
        NULL, zoom);
}

void Game::run()
{
    while (running_) {
        processInput();
        DeltaTimer::Instance()->deltaTimerUpdate();
        float dt = (float)DeltaTimer::Instance()->deltaTimerGetDeltatime();
        update(dt);
        render();
    }
}