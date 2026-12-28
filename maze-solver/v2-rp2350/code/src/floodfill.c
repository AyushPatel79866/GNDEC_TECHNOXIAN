#include "floodfill.h"
#include "config.h"
#include "maze.h"
#include <stdint.h>
#include <Arduino.h>

#define MAX_COST 255

static uint8_t flood[MAZE_SIZE][MAZE_SIZE];

void floodfill_init() {
    for (int y = 0; y < MAZE_SIZE; y++) {
        for (int x = 0; x < MAZE_SIZE; x++) {
            flood[y][x] = MAX_COST;
        }
    }
}

struct GridCell {
    int x, y;
};

#define QUEUE_SIZE (MAZE_SIZE * MAZE_SIZE)
static GridCell queue[QUEUE_SIZE];
static int q_front = 0;
static int q_back = 0;

static inline bool is_valid_cell(int x, int y) {
    return (x >= 0 && y >= 0 && x < MAZE_SIZE && y < MAZE_SIZE);
}

static inline void enqueue(int x, int y) {
    queue[q_back++] = (GridCell){x, y};
    if (q_back >= QUEUE_SIZE) q_back = 0;
}

static inline GridCell dequeue() {
    GridCell c = queue[q_front++];
    if (q_front >= QUEUE_SIZE) q_front = 0;
    return c;
}

static inline int is_queue_empty() {
    return q_front == q_back;
}

void floodfill_update(int goal_x, int goal_y) {
    floodfill_init(); // reset all costs
    q_front = q_back = 0;

    if (!is_valid_cell(goal_x, goal_y)) return;

    flood[goal_y][goal_x] = 0;
    enqueue(goal_x, goal_y);

    while (!is_queue_empty()) {
        GridCell c = dequeue();
        int cost = flood[c.y][c.x];

        for (int d_int = 0; d_int < 4; d_int++) {
            maze::Dir d = static_cast<maze::Dir>(d_int);
            int nx = c.x;
            int ny = c.y;

            switch (d) {
                case maze::NORTH: ny += 1; break;
                case maze::EAST:  nx += 1; break;
                case maze::SOUTH: ny -= 1; break;
                case maze::WEST:  nx -= 1; break;
            }

            if (!is_valid_cell(nx, ny)) continue;

            if (flood[ny][nx] > cost + 1) {
                flood[ny][nx] = cost + 1;
                enqueue(nx, ny);
            }
        }
    }
}

int floodfill_get_cost(int x, int y) {
    if (!is_valid_cell(x, y)) return MAX_COST;
    return flood[y][x];
}

maze::Dir floodfill_get_lowest_neighbor(int x, int y) {
    int min_cost = MAX_COST;
    maze::Dir best_dir = maze::NORTH;

    for (int d_int = 0; d_int < 4; d_int++) {
        maze::Dir d = static_cast<maze::Dir>(d_int);
        int nx = x, ny = y;
        switch (d) {
            case maze::NORTH: ny += 1; break;
            case maze::EAST:  nx += 1; break;
            case maze::SOUTH: ny -= 1; break;
            case maze::WEST:  nx -= 1; break;
        }

        if (!is_valid_cell(nx, ny)) continue;

        int cost = floodfill_get_cost(nx, ny);
        if (cost < min_cost) {
            min_cost = cost;
            best_dir = d;
        }
    }

    return best_dir;
}