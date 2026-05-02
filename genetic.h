#ifndef GENETIC_H
#define GENETIC_H

#include "environment.h"
#include "config.h"
#include "astar.h"

#define MAX_ROBOTS 10

typedef struct {
    int genes[MAX_PATH_LENGTH];
    int length;
} RobotPath;

typedef struct {
    RobotPath robot_paths[MAX_ROBOTS];
    int num_robots;
    double fitness;
} Chromosome;

typedef struct {
    Chromosome *individuals;
    int size;
    double best_fitness;
    int best_index;
} Population;

Population* population_create(int size, int num_robots);
void population_destroy(Population *pop);
void population_initialize(Population *pop, Environment *env, Config *cfg);
void population_evaluate_fitness(Population *pop, Environment *env, Config *cfg);
void population_evolve(Population *pop, Environment *env, Config *cfg);
void population_print_best(Population *pop, Environment *env);

#endif
