#ifndef ASTAR_H
#define ASTAR_H

#include "environment.h"

#define MAX_PATH_LENGTH 1000

typedef struct {
    Position *positions;
    int length;
    double cost;
    int robot_id;
} Path;

typedef struct {
    Path *paths;
    int num_paths;
    double total_cost;
    int survivors_covered;
} Solution;

Solution* astar_solve(Environment *env, int num_robots);
void solution_destroy(Solution *sol);
void solution_print(Solution *sol);

#endif
