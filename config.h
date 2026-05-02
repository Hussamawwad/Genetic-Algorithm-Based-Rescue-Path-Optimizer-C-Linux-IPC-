#ifndef CONFIG_H
#define CONFIG_H

typedef struct {
    int grid_size_x;
    int grid_size_y;
    int grid_size_z;
    int num_obstacles;
    int num_survivors;
    int num_robots;
    int population_size;
    int max_generations;
    double mutation_rate;
    double crossover_rate;
    int elitism_percentage;
    int tournament_size;
    double weight_survivors;
    double weight_coverage;
    double weight_length;
    double weight_risk;
    int stagnation_limit;
    int time_limit_seconds;
    int num_processes;
    int random_seed;
} Config;

void config_init_defaults(Config *config);
int config_load_from_file(Config *config, const char *filename);

#endif
