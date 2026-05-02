#include "environment.h"
#include <stdlib.h>
#include <math.h>

static double rand_double() {
    return (double)rand() / RAND_MAX;
}

Environment* environment_create(int size_x, int size_y, int size_z, 
                                int num_obstacles, int num_survivors, int seed) {
    Environment *env = malloc(sizeof(Environment));
    env->size_x = size_x;
    env->size_y = size_y;
    env->size_z = size_z;
    env->num_survivors = 0;
    env->num_entry_points = 0;
    
    srand(seed);
    
    env->grid = malloc(size_x * sizeof(uint8_t**));
    for (int x = 0; x < size_x; x++) {
        env->grid[x] = malloc(size_y * sizeof(uint8_t*));
        for (int y = 0; y < size_y; y++) {
            env->grid[x][y] = calloc(size_z, sizeof(uint8_t));
        }
    }
    
    int placed = 0;
    int attempts = 0;
    while (placed < num_obstacles && attempts < num_obstacles * 10) {
        int x = rand() % size_x;
        int y = rand() % size_y;
        int z = rand() % size_z;
        
        if (env->grid[x][y][z] == 0) {
            env->grid[x][y][z] = 1;
            placed++;
        }
        attempts++;
    }
    
    placed = 0;
    attempts = 0;
    while (placed < num_survivors && attempts < num_survivors * 20 && 
           env->num_survivors < MAX_SURVIVORS) {
        int x = rand() % size_x;
        int y = rand() % size_y;
        int z = rand() % size_z;
        
        if (env->grid[x][y][z] == 0) {
            double heat = 36.0 + rand_double() * 2.0;
            double co2 = 0.5 + rand_double() * 1.5;
            double priority = (heat / 38.0) * 0.5 + (co2 / 2.0) * 0.5;
            
            Survivor s;
            s.pos.x = x; s.pos.y = y; s.pos.z = z;
            s.heat_signature = heat;
            s.co2_level = co2;
            s.priority = priority;
            
            env->survivors[env->num_survivors++] = s;
            env->grid[x][y][z] = 2;
            placed++;
        }
        attempts++;
    }
    
    for (int z = 0; z < size_z; z++) {
        for (int x = 0; x < size_x; x++) {
            if (env->grid[x][0][z] == 0 && env->num_entry_points < MAX_ENTRY_POINTS) {
                env->entry_points[env->num_entry_points++] = (Position){x, 0, z};
            }
            if (env->grid[x][size_y-1][z] == 0 && env->num_entry_points < MAX_ENTRY_POINTS) {
                env->entry_points[env->num_entry_points++] = (Position){x, size_y-1, z};
            }
        }
        for (int y = 0; y < size_y; y++) {
            if (env->grid[0][y][z] == 0 && env->num_entry_points < MAX_ENTRY_POINTS) {
                env->entry_points[env->num_entry_points++] = (Position){0, y, z};
            }
            if (env->grid[size_x-1][y][z] == 0 && env->num_entry_points < MAX_ENTRY_POINTS) {
                env->entry_points[env->num_entry_points++] = (Position){size_x-1, y, z};
            }
        }
    }
    
    if (env->num_entry_points == 0) {
        for (int x = 0; x < size_x && env->num_entry_points < 5; x++) {
            for (int y = 0; y < size_y && env->num_entry_points < 5; y++) {
                if (env->grid[x][y][0] == 0) {
                    env->entry_points[env->num_entry_points++] = (Position){x, y, 0};
                }
            }
        }
    }
    
    return env;
}

void environment_destroy(Environment *env) {
    for (int x = 0; x < env->size_x; x++) {
        for (int y = 0; y < env->size_y; y++) {
            free(env->grid[x][y]);
        }
        free(env->grid[x]);
    }
    free(env->grid);
    free(env);
}

int environment_is_valid_position(Environment *env, int x, int y, int z) {
    if (x < 0 || x >= env->size_x) return 0;
    if (y < 0 || y >= env->size_y) return 0;
    if (z < 0 || z >= env->size_z) return 0;
    return env->grid[x][y][z] != 1;
}

int environment_get_neighbors(Environment *env, Position pos, Position *neighbors) {
    int count = 0;
    int dirs[6][3] = {{1,0,0}, {-1,0,0}, {0,1,0}, {0,-1,0}, {0,0,1}, {0,0,-1}};
    
    for (int i = 0; i < 6; i++) {
        int nx = pos.x + dirs[i][0];
        int ny = pos.y + dirs[i][1];
        int nz = pos.z + dirs[i][2];
        
        if (environment_is_valid_position(env, nx, ny, nz)) {
            neighbors[count++] = (Position){nx, ny, nz};
        }
    }
    return count;
}

int environment_manhattan_distance(Position p1, Position p2) {
    return abs(p1.x - p2.x) + abs(p1.y - p2.y) + abs(p1.z - p2.z);
}

double environment_get_risk_score(Environment *env, Position pos) {
    int risk_count = 0;
    for (int dx = -1; dx <= 1; dx++) {
        for (int dy = -1; dy <= 1; dy++) {
            for (int dz = -1; dz <= 1; dz++) {
                int nx = pos.x + dx;
                int ny = pos.y + dy;
                int nz = pos.z + dz;
                
                if (nx >= 0 && nx < env->size_x &&
                    ny >= 0 && ny < env->size_y &&
                    nz >= 0 && nz < env->size_z) {
                    if (env->grid[nx][ny][nz] == 1) {
                        risk_count++;
                    }
                }
            }
        }
    }
    return risk_count / 26.0;
}
