#ifndef ENVIRONMENT_H
#define ENVIRONMENT_H

#include <stdint.h>

#define MAX_SURVIVORS 100
#define MAX_ENTRY_POINTS 200

typedef struct {
    int x, y, z;
} Position;

typedef struct {
    Position pos;
    double priority;
    double heat_signature;
    double co2_level;
} Survivor;

typedef struct {
    int size_x, size_y, size_z;
    uint8_t ***grid;
    Survivor survivors[MAX_SURVIVORS];
    int num_survivors;
    Position entry_points[MAX_ENTRY_POINTS];
    int num_entry_points;
} Environment;

Environment* environment_create(int size_x, int size_y, int size_z, 
                                int num_obstacles, int num_survivors, int seed);
void environment_destroy(Environment *env);
int environment_is_valid_position(Environment *env, int x, int y, int z);
int environment_get_neighbors(Environment *env, Position pos, Position *neighbors);
int environment_manhattan_distance(Position p1, Position p2);
double environment_get_risk_score(Environment *env, Position pos);

#endif
