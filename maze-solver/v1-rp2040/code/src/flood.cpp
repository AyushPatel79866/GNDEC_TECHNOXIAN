/*
 * flood.cpp — Complete maze-solving logic (hardware-independent).
 *
 * Hardware is reached ONLY through the extern functions below,
 * implemented in main.cpp. This file must stay free of hardware code.
 */

#include "flood.h"

// ---- Hardware interface (implemented in src/main.cpp) ----
extern bool wallFront();
extern bool wallLeft();
extern bool wallRight();
extern void leftTurn();
extern void rightTurn();
extern void uTurn();
extern void moveOneCell();          // drive forward exactly one cell (CELL_SIZE_MM)
extern void showCoor(int x, int y); // debug display hook (OLED)

// =====================================================================
// Basic helpers
// =====================================================================

void init_coor(struct coor* c, int x, int y) {
    c->x = x;
    c->y = y;
}

void push_stack(struct stack* s, struct coor c) {
    if (s->index < MAZE_SIZE * MAZE_SIZE) {
        s->array[s->index++] = c;
    }
}

struct coor pop_stack(struct stack* s) {
    if (s->index <= 0) { // defensive: never underflow
        struct coor z; z.x = 0; z.y = 0;
        return z;
    }
    return s->array[--s->index];
}

// =====================================================================
// RUNTIME MAZE GEOMETRY
//
// The arrays are always MAZE_SIZE x MAZE_SIZE (16x16) so memory never moves.
// mazeN is how much of that array is REAL. Anything at or beyond mazeN is
// outside the maze and accessible() refuses to enter it.
// =====================================================================
int mazeN = MAZE_SIZE;
static int gGoalX0 = MAZE_SIZE / 2 - 1;
static int gGoalY0 = MAZE_SIZE / 2 - 1;
static int gGoalX1 = MAZE_SIZE / 2;
static int gGoalY1 = MAZE_SIZE / 2;

void setMazeGeometry(int n, int gx0, int gy0, int gx1, int gy1) {
    if (n < 2) n = 2;
    if (n > MAZE_SIZE) n = MAZE_SIZE;
    mazeN = n;
    if (gx0 > gx1) { int t = gx0; gx0 = gx1; gx1 = t; }
    if (gy0 > gy1) { int t = gy0; gy0 = gy1; gy1 = t; }
    if (gx0 < 0) gx0 = 0;
    if (gy0 < 0) gy0 = 0;
    if (gx1 > n - 1) gx1 = n - 1;
    if (gy1 > n - 1) gy1 = n - 1;
    gGoalX0 = gx0; gGoalY0 = gy0; gGoalX1 = gx1; gGoalY1 = gy1;
}

void init_wall_maze(struct wall_maze* wm) {
    for (int x = 0; x < MAZE_SIZE; x++) {
        for (int y = 0; y < MAZE_SIZE; y++) {
            for (int d = 0; d < 4; d++) wm->cells[x][y].walls[d] = false;
            wm->cells[x][y].visited = false;
        }
    }
    // Outer boundary is always walled - at the edge of the ACTIVE maze.
    for (int i = 0; i < mazeN; i++) {
        wm->cells[i][0].walls[SOUTH] = true;
        wm->cells[i][mazeN - 1].walls[NORTH] = true;
        wm->cells[0][i].walls[WEST] = true;
        wm->cells[mazeN - 1][i].walls[EAST] = true;
    }
}

static int manhattan(int x0, int y0, int x1, int y1) {
    int dx = x0 > x1 ? x0 - x1 : x1 - x0;
    int dy = y0 > y1 ? y0 - y1 : y1 - y0;
    return dx + dy;
}

void init_distance_maze(struct dist_maze* dm, struct coor* c, int center) {
    for (int x = 0; x < MAZE_SIZE; x++) {
        for (int y = 0; y < MAZE_SIZE; y++) {
            if (x >= mazeN || y >= mazeN) {
                // Outside the active maze: unreachable, never a goal.
                dm->distance[x][y] = FLOOD_INF;
                continue;
            }
            if (center) {
                // Distance to the nearest cell of the goal RECTANGLE.
                // For 16x16 that rectangle is the 4 centre cells; for a 3x3
                // practice maze it can be a single cell.
                int d = FLOOD_INF;
                for (int gx = gGoalX0; gx <= gGoalX1; gx++) {
                    for (int gy = gGoalY0; gy <= gGoalY1; gy++) {
                        int d2 = manhattan(x, y, gx, gy);
                        if (d2 < d) d = d2;
                    }
                }
                dm->distance[x][y] = d;
            } else {
                dm->distance[x][y] = manhattan(x, y, c->x, c->y);
            }
        }
    }
}

// =====================================================================
// Wall bookkeeping
// =====================================================================

static void neighborCoor(int x, int y, int direction, int* nx, int* ny) {
    *nx = x; *ny = y;
    switch (direction) {
        case NORTH: *ny = y + 1; break;
        case EAST:  *nx = x + 1; break;
        case SOUTH: *ny = y - 1; break;
        case WEST:  *nx = x - 1; break;
    }
}

void setWall(struct wall_maze* wm, int x, int y, int direction) {
    wm->cells[x][y].walls[direction] = true;
    // Mirror into the adjacent cell — walls are shared between cells
    int nx, ny;
    neighborCoor(x, y, direction, &nx, &ny);
    if (nx >= 0 && nx < MAZE_SIZE && ny >= 0 && ny < MAZE_SIZE) {
        wm->cells[nx][ny].walls[(direction + 2) % 4] = true;
    }
}

// Replaces the continuous ADC polling from the STM32 reference
void scanWalls(struct wall_maze* wm, struct coor* c, int direction) {
    bool wFront = wallFront();
    bool wLeft = wallLeft();
    bool wRight = wallRight();

    // Map relative sensor readings (Front, Left, Right) to absolute NSEW
    // based on the direction the mouse is currently facing.
    // front = heading, right = heading+1 (cw), left = heading+3 (ccw)
    if (wFront) setWall(wm, c->x, c->y, direction);
    if (wRight) setWall(wm, c->x, c->y, (direction + 1) % 4);
    if (wLeft)  setWall(wm, c->x, c->y, (direction + 3) % 4);
}

// Can the mouse move from (x,y) in `direction`?
// a = 1 additionally requires the destination cell to be already visited.
static bool accessible(const struct wall_maze* wm, int x, int y, int direction, int a) {
    if (wm->cells[x][y].walls[direction]) return false;
    int nx, ny;
    neighborCoor(x, y, direction, &nx, &ny);
    if (nx < 0 || nx >= mazeN || ny < 0 || ny >= mazeN) return false;
    if (a && !wm->cells[nx][ny].visited) return false;
    return true;
}

// =====================================================================
// Flood-fill core
// =====================================================================

int minusOneNeighbor(struct dist_maze* dm, struct wall_maze* wm, struct coor* c, struct stack* s, int a) {
    int d = dm->distance[c->x][c->y];
    if (d == 0) return UNKNOWN; // goal cells are never updated

    // 1) Look for an accessible neighbor exactly one step closer
    for (int dir = 0; dir < 4; dir++) {
        if (!accessible(wm, c->x, c->y, dir, a)) continue;
        int nx, ny;
        neighborCoor(c->x, c->y, dir, &nx, &ny);
        if (dm->distance[nx][ny] == d - 1) return dir;
    }

    // 2) Inconsistent: relax this cell to min(accessible neighbors) + 1
    int mn = FLOOD_INF;
    for (int dir = 0; dir < 4; dir++) {
        if (!accessible(wm, c->x, c->y, dir, a)) continue;
        int nx, ny;
        neighborCoor(c->x, c->y, dir, &nx, &ny);
        if (dm->distance[nx][ny] < mn) mn = dm->distance[nx][ny];
    }
    if (mn != FLOOD_INF && dm->distance[c->x][c->y] != mn + 1) {
        dm->distance[c->x][c->y] = mn + 1;
        // Neighbors may now be inconsistent too — queue them for fix-up
        for (int dir = 0; dir < 4; dir++) {
            if (!accessible(wm, c->x, c->y, dir, a)) continue;
            struct coor n;
            neighborCoor(c->x, c->y, dir, &n.x, &n.y);
            push_stack(s, n);
        }
    }
    return UNKNOWN;
}

// Apply the turn needed to go from heading `direction` to `next_move`.
// Returns the new heading. (Same difference table as the STM32 reference.)
static int applyTurn(int direction, int next_move) {
    int difference = direction - next_move;
    switch (difference) {
        case -3: case 1: leftTurn(); break;
        case -2: case 2: uTurn(); break;
        case -1: case 3: rightTurn(); break;
    }
    return next_move;
}

// Resolve the next move, draining the fix-up stack until distances settle.
static int resolveNextMove(struct dist_maze* dm, struct wall_maze* wm, struct coor* c, struct stack* upst, int a) {
    int guard = MAZE_SIZE * MAZE_SIZE * 8; // safety: bounded relaxation work
    int next_move = minusOneNeighbor(dm, wm, c, upst, a);
    while (next_move == UNKNOWN && guard-- > 0) {
        if (upst->index == 0) break; // nothing left to fix and still no move: unreachable
        while (upst->index != 0) {
            struct coor next = pop_stack(upst);
            minusOneNeighbor(dm, wm, &next, upst, a);
        }
        next_move = minusOneNeighbor(dm, wm, c, upst, a);
    }
    return next_move;
}

// Brain-side movement wrappers. Coordinate updates happen in the callers;
// these only trigger the physical one-cell advance. Later they can select
// different speed profiles for known vs unknown cells.
void advanceOneCell(int direction, struct coor* c, struct wall_maze* wm) {
    (void)direction; (void)c; (void)wm;
    moveOneCell();
}

void advanceOneCellVisited(void) {
    moveOneCell();
}

// Adapted from the reference floodFill loop.
// PRECONDITION: the start cell has been scanned (scanWalls) and marked visited,
// and `direction` is an open direction from the current cell.
int floodFill(struct dist_maze* dm, struct coor* c, struct wall_maze* wm, int a, int direction, struct stack* upst) {
    int next_move;
    int guard = MAZE_SIZE * MAZE_SIZE * 8; // safety: bounded number of cell moves

    // The FIRST move used to be taken on faith: whatever heading the start
    // corner implied was driven, even into a wall or off the edge of the maze.
    // Consult the map before committing to it.
    if (!accessible(wm, c->x, c->y, direction, a)) {
        next_move = resolveNextMove(dm, wm, c, upst, a);
        if (next_move == UNKNOWN) return UNKNOWN;
        direction = applyTurn(direction, next_move);
    }

    while (guard-- > 0) {
        // 0. Never step into a wall or outside the maze. Without this the
        //    line below can write to cells[-1][y] and silently corrupt RAM.
        if (!accessible(wm, c->x, c->y, direction, a)) return UNKNOWN;

        // 1. Move to the next cell (logical position first, then hardware)
        switch (direction) {
            case NORTH: c->y += 1; break;
            case EAST:  c->x += 1; break;
            case SOUTH: c->y -= 1; break;
            case WEST:  c->x -= 1; break;
        }

        if (wm->cells[c->x][c->y].visited == 0) {
            advanceOneCell(direction, c, wm); // Move hardware forward 1 cell
            // 2. Scan walls using I2C ToF instead of ADC
            scanWalls(wm, c, direction);
            wm->cells[c->x][c->y].visited = 1;
        } else {
            advanceOneCellVisited();
        }
        showCoor(c->x, c->y);

        // 3. Target Reached Check
        if (dm->distance[c->x][c->y] == 0) {
            return direction;
        }

        // 4. Update Manhattan distances (iterative flood fix-up)
        next_move = resolveNextMove(dm, wm, c, upst, a);
        if (next_move == UNKNOWN) return UNKNOWN; // target unreachable

        // 5. Hardware turns
        direction = applyTurn(direction, next_move);
    }
    return UNKNOWN;
}

// =====================================================================
// Post-exploration: exact distances + speed run
// =====================================================================

// Recompute exact distances from all distance-0 cells using only known walls.
// No physical movement. Uses upst as a scratch worklist (cleared on entry/exit).
// a = 1: only propagate between visited cells (safe for speed runs).
int logicalFlood(struct dist_maze* dm, struct coor* c, struct wall_maze* wm, int a, int direction, struct stack* upst) {
    (void)direction;
    upst->index = 0;

    // Reset all non-goal distances, then seed the worklist with goal cells
    for (int x = 0; x < mazeN; x++) {
    for (int y = 0; y < mazeN; y++) {
        if (dm->distance[x][y] != 0) dm->distance[x][y] = FLOOD_INF;
    }
}
    for (int x = 0; x < mazeN; x++) {
        for (int y = 0; y < mazeN; y++) {
            if (dm->distance[x][y] == 0) {
                if (a && !wm->cells[x][y].visited) continue; // can't route through unvisited goal
                struct coor g; g.x = x; g.y = y;
                push_stack(upst, g);
            }
        }
    }

    // Worklist relaxation (converges to exact shortest distances)
    while (upst->index > 0) {
        struct coor p = pop_stack(upst);
        int pd = dm->distance[p.x][p.y];
        for (int dir = 0; dir < 4; dir++) {
            if (!accessible(wm, p.x, p.y, dir, a)) continue;
            int nx, ny;
            neighborCoor(p.x, p.y, dir, &nx, &ny);
            if (pd + 1 < dm->distance[nx][ny]) {
                dm->distance[nx][ny] = pd + 1;
                struct coor n; n.x = nx; n.y = ny;
                push_stack(upst, n);
            }
        }
    }

    // First move from the mouse's current cell
    int d = dm->distance[c->x][c->y];
    if (d == 0) return UNKNOWN; // already at goal
    for (int dir = 0; dir < 4; dir++) {
        if (!accessible(wm, c->x, c->y, dir, a)) continue;
        int nx, ny;
        neighborCoor(c->x, c->y, dir, &nx, &ny);
        if (dm->distance[nx][ny] == d - 1) return dir;
    }
    return UNKNOWN;
}

// Physically drive the shortest known path to the nearest distance-0 cell.
// Call logicalFlood first so distances are exact. a = 1 -> visited cells only.
void shortestPath(struct dist_maze* dm, struct coor* c, struct wall_maze* wm, int a, int direction, struct stack* upst) {
    int guard = MAZE_SIZE * MAZE_SIZE * 4;
    while (dm->distance[c->x][c->y] != 0 && guard-- > 0) {
        int next_move = resolveNextMove(dm, wm, c, upst, a);
        if (next_move == UNKNOWN) return; // no known route

        direction = applyTurn(direction, next_move);
        moveOneCell();
        switch (direction) {
            case NORTH: c->y += 1; break;
            case EAST:  c->x += 1; break;
            case SOUTH: c->y -= 1; break;
            case WEST:  c->x -= 1; break;
        }
        showCoor(c->x, c->y);
    }
}
