#include "config.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

void config_init_defaults(Config *config) {
    config->grid_size_x = 20;
    config->grid_size_y = 20;
    config->grid_size_z = 5;
    config->num_obstacles = 150;
    config->num_survivors = 10;
    config->num_robots = 3;
    config->population_size = 50;
    config->max_generations = 200;
    config->mutation_rate = 0.15;
    config->crossover_rate = 0.8;
    config->elitism_percentage = 10;
    config->tournament_size = 5;
    config->weight_survivors = 100.0;
    config->weight_coverage = 50.0;
    config->weight_length = 1.0;
    config->weight_risk = 10.0;
    config->stagnation_limit = 30;
    config->time_limit_seconds = 300;
    config->num_processes = 4;
    config->random_seed = 0;  // 0 = use time(NULL) for randomness
}

int config_load_from_file(Config *config, const char *filename) {
    FILE *file = fopen(filename, "r");
    if (!file) {
        return 0;
    }
    
    char line[256];
    while (fgets(line, sizeof(line), file)) {
        char key[64], value[64];
        if (line[0] == '#' || line[0] == '\n') continue;
        
        if (sscanf(line, "%[^=]=%s", key, value) == 2) {
            if (strcmp(key, "GRID_SIZE_X") == 0) config->grid_size_x = atoi(value);
            else if (strcmp(key, "GRID_SIZE_Y") == 0) config->grid_size_y = atoi(value);
            else if (strcmp(key, "GRID_SIZE_Z") == 0) config->grid_size_z = atoi(value);
            else if (strcmp(key, "NUM_OBSTACLES") == 0) config->num_obstacles = atoi(value);
            else if (strcmp(key, "NUM_SURVIVORS") == 0) config->num_survivors = atoi(value);
            else if (strcmp(key, "NUM_ROBOTS") == 0) config->num_robots = atoi(value);
            else if (strcmp(key, "POPULATION_SIZE") == 0) config->population_size = atoi(value);
            else if (strcmp(key, "MAX_GENERATIONS") == 0) config->max_generations = atoi(value);
            else if (strcmp(key, "MUTATION_RATE") == 0) config->mutation_rate = atof(value);
            else if (strcmp(key, "CROSSOVER_RATE") == 0) config->crossover_rate = atof(value);
            else if (strcmp(key, "ELITISM_PERCENTAGE") == 0) config->elitism_percentage = atoi(value);
            else if (strcmp(key, "TOURNAMENT_SIZE") == 0) config->tournament_size = atoi(value);
            else if (strcmp(key, "WEIGHT_SURVIVORS") == 0) config->weight_survivors = atof(value);
            else if (strcmp(key, "WEIGHT_COVERAGE") == 0) config->weight_coverage = atof(value);
            else if (strcmp(key, "WEIGHT_LENGTH") == 0) config->weight_length = atof(value);
            else if (strcmp(key, "WEIGHT_RISK") == 0) config->weight_risk = atof(value);
            else if (strcmp(key, "STAGNATION_LIMIT") == 0) config->stagnation_limit = atoi(value);
            else if (strcmp(key, "TIME_LIMIT_SECONDS") == 0) config->time_limit_seconds = atoi(value);
            else if (strcmp(key, "NUM_PROCESSES") == 0) config->num_processes = atoi(value);
            else if (strcmp(key, "RANDOM_SEED") == 0) config->random_seed = atoi(value);
        }
    }
    
    fclose(file);
    return 1;
}
