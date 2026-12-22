#include "raylib.h"
#include "raymath.h"
#include <algorithm>
#include <cmath>
#include <queue>
#include <vector>

// World units are tiles; multiply by TS only when drawing.
constexpr int W = 25, H = 15, TS = 40;
constexpr float RANGE = 7.0f, HALF_FOV = 45.0f * DEG2RAD;

const char* MAP[H] = {
    "#########################",
    "#.......#.........#.....#",
    "#.......#.........#..O..#",
    "#..CC...#...CC....#.....#",
    "#.......................#",
    "#.......#.........#.....#",
    "####.####.........###.###",
    "#...........CC..........#",
    "#...........CC..........#",
    "###.######......####.####",
    "#.......#.......#.......#",
    "#..CC...........#...CC..#",
    "#.......#..CC...........#",
    "#.P.....#.......#.....X.#",
    "#########################"};

bool Solid(int x, int y) {
    return x < 0 || y < 0 || x >= W || y >= H || MAP[y][x] == '#' || MAP[y][x] == 'C';
}
Vector2 Center(int x, int y) { return {x + 0.5f, y + 0.5f}; }
Vector2 Dir(float a) { return {cosf(a), sinf(a)}; }

// DDA: distance along a unit direction until a solid tile, capped at maxDist.
float RayCast(Vector2 o, Vector2 d, float maxDist) {
    int x = (int)o.x, y = (int)o.y;
    int sx = d.x < 0 ? -1 : 1, sy = d.y < 0 ? -1 : 1;
    float dx = d.x != 0 ? fabsf(1 / d.x) : 1e9f;
    float dy = d.y != 0 ? fabsf(1 / d.y) : 1e9f;
    float tx = (d.x < 0 ? o.x - x : x + 1 - o.x) * dx;
    float ty = (d.y < 0 ? o.y - y : y + 1 - o.y) * dy;
    while (true) {
        float t;
        if (tx < ty) { t = tx; tx += dx; x += sx; }
        else         { t = ty; ty += dy; y += sy; }
        if (t >= maxDist) return maxDist;
        if (Solid(x, y)) return t;
    }
}

// Breadth-first search so guards walk around walls instead of into them.
std::vector<Vector2> FindPath(Vector2 from, Vector2 to) {
    int start = (int)from.y * W + (int)from.x, goal = (int)to.y * W + (int)to.x;
    std::vector<int> parent(W * H, -1);
    std::queue<int> open;
    parent[start] = start;
    open.push(start);
    while (!open.empty() && parent[goal] < 0) {
        int c = open.front(); open.pop();
        for (int n : {c - 1, c + 1, c - W, c + W}) {
            if (Solid(n % W, n / W) || parent[n] >= 0) continue;
            parent[n] = c;
            open.push(n);
        }
    }
    std::vector<Vector2> path;
    if (parent[goal] < 0) return path;
    for (int c = goal; c != start; c = parent[c]) path.push_back(Center(c % W, c / W));
    std::reverse(path.begin(), path.end());
    return path;
}

enum class State { Patrol, Investigate, Alert };

struct Guard {
    std::vector<Vector2> route;
    Vector2 pos{}, target{};
    std::vector<Vector2> path;
    State state = State::Patrol;
    size_t waypoint = 1;
    float facing = 0, suspicion = 0, lostTimer = 0, lookTimer = 0, repath = 0;

    explicit Guard(std::vector<Vector2> r) : route(std::move(r)), pos(route[0]) {}

    bool CanSee(Vector2 p) const {
        Vector2 to = Vector2Subtract(p, pos);
        float dist = Vector2Length(to);
        if (dist > RANGE) return false;                          // 1. distance
        if (dist < 0.01f) return true;
        Vector2 n = Vector2Scale(to, 1 / dist);
        if (Vector2DotProduct(n, Dir(facing)) < cosf(HALF_FOV)) return false;  // 2. FOV
        return RayCast(pos, n, dist) >= dist;                    // 3. occlusion
    }

    void GoTo(Vector2 t) { target = t; path = FindPath(pos, t); }

    void Investigate(Vector2 spot) {
        state = State::Investigate;
        lookTimer = 3.5f;
        GoTo(spot);
    }

    void Hear(Vector2 spot, float radius) {
        if (state != State::Alert && Vector2Distance(pos, spot) <= radius) Investigate(spot);
    }

    void Move(float speed, float dt) {
        if (path.empty()) return;
        Vector2 to = Vector2Subtract(path.front(), pos);
        if (Vector2Length(to) > 0.01f) facing = atan2f(to.y, to.x);
        pos = Vector2MoveTowards(pos, path.front(), speed * dt);
        if (Vector2Distance(pos, path.front()) < 0.01f) path.erase(path.begin());
    }

    void Update(Vector2 player, float dt) {
        bool seen = CanSee(player);
        float rate = Vector2Distance(pos, player) < 3 ? 3.0f : 1.3f;
        suspicion = Clamp(suspicion + (seen ? rate : -0.4f) * dt, 0, 1);
        if (suspicion >= 1 && seen) state = State::Alert;

        switch (state) {
        case State::Patrol:
            if (suspicion > 0.3f && seen) { Investigate(player); break; }
            if (path.empty()) {
                if (Vector2Distance(pos, route[waypoint]) < 0.1f)
                    waypoint = (waypoint + 1) % route.size();
                GoTo(route[waypoint]);
            }
            Move(1.8f, dt);
            break;
        case State::Investigate:
            if (seen) {  // stare at the clue while suspicion builds
                facing = atan2f(player.y - pos.y, player.x - pos.x);
                target = player;
                path = FindPath(pos, player);
                Move(1.0f, dt);
            } else if (!path.empty()) {
                Move(2.2f, dt);
            } else {
                facing += 2.0f * dt;  // look around
                lookTimer -= dt;
                if (lookTimer <= 0) { state = State::Patrol; path.clear(); }
            }
            break;
        case State::Alert:
            lostTimer = seen ? 0 : lostTimer + dt;
            if (seen) target = player;
            repath -= dt;
            if (repath <= 0) { path = FindPath(pos, target); repath = 0.25f; }
            Move(3.3f, dt);
            if (seen) facing = atan2f(player.y - pos.y, player.x - pos.x);
            if (lostTimer > 3) Investigate(target);
            break;
        }
    }

    void Draw() const {
        Color c = state == State::Patrol ? GREEN : state == State::Investigate ? ORANGE : RED;
        Vector2 o = Vector2Scale(pos, TS);
        const int rays = 40;
        Vector2 prev{};
        for (int i = 0; i <= rays; i++) {
            Vector2 d = Dir(facing - HALF_FOV + 2 * HALF_FOV * i / rays);
            Vector2 hit = Vector2Scale(Vector2Add(pos, Vector2Scale(d, RayCast(pos, d, RANGE))), TS);
            if (i > 0) DrawTriangle(o, hit, prev, Fade(c, 0.22f));
            prev = hit;
        }
        DrawCircleV(o, 13, c);
        DrawLineEx(o, Vector2Add(o, Vector2Scale(Dir(facing), 20)), 3, RAYWHITE);
        if (suspicion > 0) DrawRectangle(o.x - 15, o.y - 24, 30 * suspicion, 5, YELLOW);
    }
};

struct Game {
    Vector2 player = Center(2, 13), noise{};
    float noiseFx = 0, noiseRadius = 0, stepTimer = 0;
    bool hasIntel = false, won = false, lost = false;
    int stones = 3;
    std::vector<Guard> guards{
        Guard({Center(2, 7), Center(10, 7), Center(10, 8), Center(2, 8)}),
        Guard({Center(10, 2), Center(16, 2), Center(16, 5), Center(10, 5)}),
        Guard({Center(20, 1), Center(23, 1), Center(23, 5), Center(20, 5)}),
        Guard({Center(18, 10), Center(23, 10), Center(23, 12), Center(18, 12)})};

    void MakeNoise(Vector2 at, float radius) {
        noise = at; noiseRadius = radius; noiseFx = 0.5f;
        for (auto& g : guards) g.Hear(at, radius);
    }

    static bool Blocked(Vector2 p) {
        const float r = 0.3f;
        return Solid(p.x - r, p.y - r) || Solid(p.x + r, p.y - r) ||
               Solid(p.x - r, p.y + r) || Solid(p.x + r, p.y + r);
    }

    void Update(float dt) {
        noiseFx -= dt;
        Vector2 in{float(IsKeyDown(KEY_D) - IsKeyDown(KEY_A)),
                   float(IsKeyDown(KEY_S) - IsKeyDown(KEY_W))};
        bool sneak = IsKeyDown(KEY_LEFT_SHIFT);
        Vector2 v = Vector2Scale(Vector2Normalize(in), (sneak ? 1.8f : 3.5f) * dt);
        if (!Blocked({player.x + v.x, player.y})) player.x += v.x;
        if (!Blocked({player.x, player.y + v.y})) player.y += v.y;

        stepTimer -= dt;
        if (!sneak && Vector2Length(in) > 0 && stepTimer <= 0) {
            MakeNoise(player, 3.0f);
            stepTimer = 0.35f;
        }

        if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT) && stones > 0) {
            Vector2 to = Vector2Subtract(Vector2Scale(GetMousePosition(), 1.0f / TS), player);
            Vector2 d = Vector2Normalize(to);
            float want = std::min(Vector2Length(to), 8.0f);
            float dist = std::max(RayCast(player, d, want) - 0.05f, 0.0f);
            MakeNoise(Vector2Add(player, Vector2Scale(d, dist)), 7.0f);
            stones--;
        }

        for (auto& g : guards) {
            g.Update(player, dt);
            if (g.state == State::Alert && Vector2Distance(g.pos, player) < 0.6f) lost = true;
        }

        char tile = MAP[(int)player.y][(int)player.x];
        if (tile == 'O') hasIntel = true;
        if (tile == 'X' && hasIntel) won = true;
    }

    void Draw() const {
        for (int y = 0; y < H; y++)
            for (int x = 0; x < W; x++) {
                char t = MAP[y][x];
                Color c = t == '#' ? GRAY : t == 'C' ? BROWN
                        : t == 'X' ? (hasIntel ? LIME : DARKGREEN) : Color{30, 32, 40, 255};
                DrawRectangle(x * TS, y * TS, TS - 1, TS - 1, c);
                if (t == 'O' && !hasIntel) DrawCircle(x * TS + 20, y * TS + 20, 8, GOLD);
            }
        for (const auto& g : guards) g.Draw();
        DrawCircleV(Vector2Scale(player, TS), 12, SKYBLUE);
        if (noiseFx > 0)
            DrawCircleLines(noise.x * TS, noise.y * TS, noiseRadius * TS * (1 - noiseFx), WHITE);

        DrawText(TextFormat("WASD move  Shift sneak  Click throw (%i)  R restart   %s", stones,
                            hasIntel ? "Get to the EXIT" : "Steal the INTEL"),
                 10, H * TS + 6, 18, RAYWHITE);
        if (won)  DrawText("MISSION COMPLETE", 300, 280, 40, LIME);
        if (lost) DrawText("CAUGHT - press R", 300, 280, 40, RED);
    }
};

int main() {
    InitWindow(W * TS, H * TS + 30, "Facility Infiltrator");
    SetTargetFPS(60);
    Game game;
    while (!WindowShouldClose()) {
        if (IsKeyPressed(KEY_R)) game = Game{};
        if (!game.won && !game.lost) game.Update(std::min(GetFrameTime(), 0.05f));
        BeginDrawing();
        ClearBackground(BLACK);
        game.Draw();
        EndDrawing();
    }
    CloseWindow();
}
