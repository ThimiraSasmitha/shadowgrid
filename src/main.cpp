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
