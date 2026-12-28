/*
 * flood.h — Maze-solving "brain" interface (hardware-independent).
 *
 * Ported/modernized from the STM32 Micromouse reference (jlammwe, 2018).
 * All STM32 dependencies removed. Array sizes come from config.h.
 *
 * Coordinate system: cells[x][y], 0-indexed.
 *   x grows EAST, y grows NORTH. Start = (0,0). Goal = 4 center cells.
 */

#ifndef FLOOD_H_
#define FLOOD_H_

#include <Arduino.h>
#include "config.h"

// Absolute directions (clockwise)
#define NORTH 0
#define EAST 1
#define SOUTH 2
#define WEST 3
#define UNKNOWN 4

// "Infinite" distance for flood updates (no path can be longer than every cell)
#define FLOOD_INF (MAZE_SIZE * MAZE_SIZE)

// define structures needed for flood fill
struct cell_info {
	// walls indexed by NORTH/EAST/SOUTH/WEST
	bool walls[4];
	bool visited;
};

// struct to hold cell info
struct wall_maze {
	struct cell_info cells[MAZE_SIZE][MAZE_SIZE];
};

// struct to hold distance info
struct dist_maze {
	int distance[MAZE_SIZE][MAZE_SIZE];
};

// struct to hold coordinates
struct coor {
	int x;
	int y;
};

// stack for iterative floodfill
struct stack {
	struct coor array[MAZE_SIZE * MAZE_SIZE];
	int index;
};

// Initialize distance array with optimistic Manhattan distances.
// c      = target coordinate (used when center == 0)
// center = 1 to flood toward the 4 center goal cells, 0 to flood toward c
void init_distance_maze(struct dist_maze* dm, struct coor* c, int center);

// ---- Runtime maze geometry -------------------------------------------
// Arrays stay MAZE_SIZE x MAZE_SIZE; mazeN says how much of that is REAL.
// Lets one binary run a small practice maze and the 16x16 competition maze.
extern int mazeN;
// n   = active maze is n x n cells
// gx0,gy0 .. gx1,gy1 = inclusive goal rectangle (equal values = single cell)
void setMazeGeometry(int n, int gx0, int gy0, int gx1, int gy1);


// Initialize wall maze: all unvisited, only outer boundary walls set
void init_wall_maze(struct wall_maze* wm);

// Initialize coordinate
void init_coor(struct coor* c, int x, int y);

// Pop coordinates from stack
struct coor pop_stack(struct stack* s);

// Push coordinates into stack
void push_stack(struct stack* s, struct coor c);

// Set a wall in a cell AND mirror it into the adjacent cell (shared walls)
void setWall(struct wall_maze* wm, int x, int y, int direction);

// Read ToF sensors and record walls of the current cell (replaces STM32 ADC polling)
void scanWalls(struct wall_maze* wm, struct coor* c, int direction);

// Find the accessible neighbor whose distance is exactly current-1.
// Returns its direction, or UNKNOWN after relaxing this cell's distance
// (pushing affected neighbors onto s for iterative fix-up).
// a = 1 restricts movement to already-visited cells (safe speed runs).
int minusOneNeighbor(struct dist_maze* dm, struct wall_maze* wm, struct coor* c, struct stack* s, int a);

// Physically explore toward the nearest distance-0 cell, mapping walls on the way.
// Returns the heading on arrival (or UNKNOWN if the target is unreachable).
int floodFill(struct dist_maze* dm, struct coor* c, struct wall_maze* wm, int a, int direction, struct stack* upst);

// Recompute exact distances from all distance-0 cells using known walls only
// (no physical movement). a = 1 restricts paths to visited cells.
// Returns the first move direction from c, or UNKNOWN if no path.
int logicalFlood(struct dist_maze* dm, struct coor* c, struct wall_maze* wm, int a, int direction, struct stack* upst);

// Physically drive the shortest known path to the nearest distance-0 cell.
// Call logicalFlood first for exact distances. a = 1 -> visited cells only.
void shortestPath(struct dist_maze* dm, struct coor* c, struct wall_maze* wm, int a, int direction, struct stack* upst);

// Brain-side movement wrappers (delegate to hardware moveOneCell())
void advanceOneCell(int direction, struct coor* c, struct wall_maze* wm);
void advanceOneCellVisited(void);

#endif /* FLOOD_H_ */
