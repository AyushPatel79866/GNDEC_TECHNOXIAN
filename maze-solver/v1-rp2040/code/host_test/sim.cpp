// =====================================================================
// sim.cpp — Host-side maze simulator to verify the flood-fill brain
// without any hardware. Implements the same extern interface main.cpp
// provides on the robot, backed by a simulated "true" maze.
//
// Build:  g++ -std=c++17 -Wall -Wextra -I host_test/stubs -I include
//              src/flood.cpp host_test/sim.cpp -o host_test/sim
// =====================================================================

#include <cstdio>
#include <cstring>
#include "flood.h"

// ---- Simulated physical maze & robot state ----
static bool trueWalls[MAZE_SIZE][MAZE_SIZE][4];
static int simX, simY, simHeading;
static int crashes = 0;
static int desyncs = 0;
static int cellsMoved = 0;

static void addTrueWall(int x, int y, int dir) {
    trueWalls[x][y][dir] = true;
    int nx = x, ny = y;
    switch (dir) {
        case NORTH: ny = y + 1; break;
        case EAST:  nx = x + 1; break;
        case SOUTH: ny = y - 1; break;
        case WEST:  nx = x - 1; break;
    }
    if (nx >= 0 && nx < MAZE_SIZE && ny >= 0 && ny < MAZE_SIZE)
        trueWalls[nx][ny][(dir + 2) % 4] = true;
}

static void buildBoundary() {
    memset(trueWalls, 0, sizeof(trueWalls));
    for (int i = 0; i < MAZE_SIZE; i++) {
        addTrueWall(i, 0, SOUTH);
        addTrueWall(i, MAZE_SIZE - 1, NORTH);
        addTrueWall(0, i, WEST);
        addTrueWall(MAZE_SIZE - 1, i, EAST);
    }
}

// ---- Hardware interface implementation (what main.cpp does on the robot) ----
bool wallFront() { return trueWalls[simX][simY][simHeading]; }
bool wallRight() { return trueWalls[simX][simY][(simHeading + 1) % 4]; }
bool wallLeft()  { return trueWalls[simX][simY][(simHeading + 3) % 4]; }
void leftTurn()  { simHeading = (simHeading + 3) % 4; }
void rightTurn() { simHeading = (simHeading + 1) % 4; }
void uTurn()     { simHeading = (simHeading + 2) % 4; }

void moveOneCell() {
    if (trueWalls[simX][simY][simHeading]) {
        crashes++;
        printf("  !! CRASH into wall at (%d,%d) heading %d\n", simX, simY, simHeading);
        return;
    }
    switch (simHeading) {
        case NORTH: simY++; break;
        case EAST:  simX++; break;
        case SOUTH: simY--; break;
        case WEST:  simX--; break;
    }
    cellsMoved++;
}

// Brain reports its believed coordinates -> verify against simulated truth
void showCoor(int x, int y) {
    if (x != simX || y != simY) {
        desyncs++;
        printf("  !! DESYNC brain(%d,%d) vs sim(%d,%d)\n", x, y, simX, simY);
    }
}

// ---- Test driver ----
static bool runFullMission(const char* name) {
    static struct wall_maze wm;
    static struct dist_maze dm;
    static struct stack st;
    static struct coor pos;
    bool ok = true;

    const int c0 = MAZE_SIZE / 2 - 1, c1 = MAZE_SIZE / 2;

    // ---- 1. Explore to center ----
    init_wall_maze(&wm);
    struct coor start; init_coor(&start, 0, 0);
    init_distance_maze(&dm, &start, 1);
    st.index = 0;
    init_coor(&pos, 0, 0);
    simX = 0; simY = 0; simHeading = NORTH;
    crashes = 0; desyncs = 0; cellsMoved = 0;

    scanWalls(&wm, &pos, NORTH); // scan start cell before moving
    wm.cells[0][0].visited = true;

    int dir = floodFill(&dm, &pos, &wm, 0, NORTH, &st);
    bool atCenter = (dm.distance[pos.x][pos.y] == 0) &&
                    (pos.x == c0 || pos.x == c1) && (pos.y == c0 || pos.y == c1);
    printf("[%s] explore : pos(%2d,%2d) dir=%d moved=%3d crashes=%d desyncs=%d atCenter=%d\n",
           name, pos.x, pos.y, dir, cellsMoved, crashes, desyncs, atCenter);
    ok = ok && atCenter && crashes == 0 && desyncs == 0 && dir != UNKNOWN;

    // ---- 2. Return to start over visited cells ----
    init_distance_maze(&dm, &start, 0);
    logicalFlood(&dm, &pos, &wm, 1, dir, &st);
    crashes = 0; desyncs = 0; cellsMoved = 0;
    shortestPath(&dm, &pos, &wm, 1, simHeading, &st);
    printf("[%s] return  : pos(%2d,%2d) moved=%3d crashes=%d desyncs=%d\n",
           name, pos.x, pos.y, cellsMoved, crashes, desyncs);
    ok = ok && pos.x == 0 && pos.y == 0 && crashes == 0 && desyncs == 0;

    // ---- 3. Speed run back to center ----
    init_distance_maze(&dm, &start, 1);
    logicalFlood(&dm, &pos, &wm, 1, simHeading, &st);
    crashes = 0; desyncs = 0; cellsMoved = 0;
    int speedRunStartDist = dm.distance[pos.x][pos.y];
    shortestPath(&dm, &pos, &wm, 1, simHeading, &st);
    bool atCenter2 = (dm.distance[pos.x][pos.y] == 0);
    printf("[%s] speedrun: pos(%2d,%2d) moved=%3d (exact dist %d) crashes=%d desyncs=%d atCenter=%d\n",
           name, pos.x, pos.y, cellsMoved, speedRunStartDist, crashes, desyncs, atCenter2);
    ok = ok && atCenter2 && crashes == 0 && desyncs == 0 && cellsMoved == speedRunStartDist;

    return ok;
}

int main() {
    int failures = 0;

    // ---- Test A: empty maze (boundary walls only) ----
    buildBoundary();
    if (!runFullMission("A empty ")) failures++;

    // ---- Test B: maze with detours and a single center entrance ----
    buildBoundary();
    addTrueWall(0, 0, EAST); // classic start cell: 3 walls, opening north
    // Horizontal baffle forcing an eastward detour
    for (int x = 0; x <= 2; x++) addTrueWall(x, 3, NORTH);
    // Vertical baffle
    for (int y = 4; y <= 9; y++) addTrueWall(3, y, EAST);
    // Wall row with a single gap at x==8
    for (int x = 5; x <= 9; x++) if (x != 8) addTrueWall(x, 6, NORTH);
    // Center block: single entrance at (8,7) from the south
    addTrueWall(7, 7, WEST); addTrueWall(7, 7, SOUTH);
    addTrueWall(7, 8, WEST); addTrueWall(7, 8, NORTH);
    addTrueWall(8, 8, NORTH); addTrueWall(8, 8, EAST);
    addTrueWall(8, 7, EAST);
    if (!runFullMission("B detour")) failures++;

    if (failures) printf("\nFAILURES: %d\n", failures);
    else printf("\nALL TESTS PASSED\n");
    return failures ? 1 : 0;
}
