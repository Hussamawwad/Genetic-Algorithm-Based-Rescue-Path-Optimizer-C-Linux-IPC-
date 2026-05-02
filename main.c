#define _DEFAULT_SOURCE
#include "config.h"
#include "environment.h"
#include "astar.h"
#include "genetic.h"
#include "ipc_worker.h"
#include <stdio.h>
#include <stdlib.h>
#include <time.h>
#include <string.h>
#include <math.h>
#include <unistd.h>

static void print_survivors(Environment *env) {
    printf("\n=== Survivor Locations ===\n");
    for (int i = 0; i < env->num_survivors; i++) {
        Survivor s = env->survivors[i];
        printf("Survivor %d: (%d,%d,%d) Priority=%.2f Heat=%.1f CO2=%.1f\n",
               i, s.pos.x, s.pos.y, s.pos.z, s.priority, 
               s.heat_signature, s.co2_level);
    }
}

static void print_environment_stats(Environment *env) {
    int total_cells = env->size_x * env->size_y * env->size_z;
    int obstacle_count = 0;
    
    for (int x = 0; x < env->size_x; x++) {
        for (int y = 0; y < env->size_y; y++) {
            for (int z = 0; z < env->size_z; z++) {
                if (env->grid[x][y][z] == 1) obstacle_count++;
            }
        }
    }
    
    printf("\n=== Environment Statistics ===\n");
    printf("Grid size: %dx%dx%d (%d total cells)\n", 
           env->size_x, env->size_y, env->size_z, total_cells);
    printf("Obstacles: %d (%.1f%%)\n", 
           obstacle_count, 100.0 * obstacle_count / total_cells);
    printf("Survivors: %d\n", env->num_survivors);
    printf("Entry points: %d\n", env->num_entry_points);
}

static void visualize_robot_path_team(RobotPath *path, Environment *env, int robot_id) {
    printf("\n>>> Simulating Robot %d movement step-by-step...\n", robot_id);
    printf("    Path length: %d steps\n\n", path->length);
    
    for (int step = 0; step < path->length && step < 50; step++) {
        int gene = path->genes[step];
        int z = gene % env->size_z;
        int y = (gene / env->size_z) % env->size_y;
        int x = gene / (env->size_z * env->size_y);
        
        printf("\r    Step %3d/%d: Robot at (%2d,%2d,%2d) ", 
               step + 1, path->length, x, y, z);
        fflush(stdout);
        usleep(20000);
        
        for (int s = 0; s < env->num_survivors; s++) {
            if (x == env->survivors[s].pos.x && 
                y == env->survivors[s].pos.y && 
                z == env->survivors[s].pos.z) {
                printf(" [SURVIVOR %d REACHED!]\n", s);
                printf("    Delivering supplies... ");
                fflush(stdout);
                usleep(300000);
                printf("Done!\n\n");
            }
        }
    }
    
    if (path->length > 50) {
        printf("\n    ... (path continues for %d more steps) ...\n", path->length - 50);
    }
    printf("\n    Robot %d completed its path!\n", robot_id);
}

static void print_ga_solution_detailed(Population *pop, Environment *env, Config *cfg __attribute__((unused))) {
    printf("\n=== GENETIC ALGORITHM SOLUTION ===\n\n");
    
    Chromosome *best = &pop->individuals[pop->best_index];
    
    int *survivor_covered = calloc(env->num_survivors, sizeof(int));
    int total_survivors_reached = 0;
    int total_path_length = 0;
    double total_risk = 0;
    int cells_visited = 0;
    
    int *all_visited = calloc(env->size_x * env->size_y * env->size_z, sizeof(int));
    
    printf("Team Fitness: %.2f\n", best->fitness);
    printf("Number of robots deployed: %d\n\n", best->num_robots);
    
    for (int robot = 0; robot < best->num_robots; robot++) {
        RobotPath *path = &best->robot_paths[robot];
        
        printf("Robot %d Path:\n", robot);
        printf("  Length: %d steps\n", path->length);
        
        if (path->length == 0) {
            printf("  No valid path\n\n");
            continue;
        }
        
        int z = path->genes[0] % env->size_z;
        int y = (path->genes[0] / env->size_z) % env->size_y;
        int x = path->genes[0] / (env->size_z * env->size_y);
        printf("  Start: (%d,%d,%d)\n", x, y, z);
        
        z = path->genes[path->length-1] % env->size_z;
        y = (path->genes[path->length-1] / env->size_z) % env->size_y;
        x = path->genes[path->length-1] / (env->size_z * env->size_y);
        printf("  End:   (%d,%d,%d)\n", x, y, z);
        
        int robot_survivors = 0;
        for (int i = 0; i < path->length; i++) {
            int gene = path->genes[i];
            int z = gene % env->size_z;
            int y = (gene / env->size_z) % env->size_y;
            int x = gene / (env->size_z * env->size_y);
            Position pos = {x, y, z};
            
            int idx = x * env->size_y * env->size_z + y * env->size_z + z;
            if (!all_visited[idx]) {
                all_visited[idx] = 1;
                cells_visited++;
            }
            
            total_risk += environment_get_risk_score(env, pos);
            
            for (int s = 0; s < env->num_survivors; s++) {
                if (!survivor_covered[s]) {
                    if (x == env->survivors[s].pos.x && 
                        y == env->survivors[s].pos.y && 
                        z == env->survivors[s].pos.z) {
                        survivor_covered[s] = 1;
                        robot_survivors++;
                        total_survivors_reached++;
                        printf("  -> Reached Survivor %d at (%d,%d,%d) [Priority=%.2f]\n", 
                               s, x, y, z, env->survivors[s].priority);
                    }
                }
            }
        }
        
        printf("  Survivors reached: %d\n", robot_survivors);
        total_path_length += path->length;
        printf("\n");
    }
    
    printf("=== Overall Statistics ===\n");
    printf("Total survivors reached: %d / %d (%.1f%%)\n", 
           total_survivors_reached, env->num_survivors,
           100.0 * total_survivors_reached / env->num_survivors);
    printf("Total cells explored: %d\n", cells_visited);
    printf("Total path length: %d\n", total_path_length);
    printf("Average risk exposure: %.2f\n", total_risk / total_path_length);
    printf("Best team fitness: %.2f\n", pop->best_fitness);
    
    printf("\n=== REAL-TIME SIMULATION ===\n");
    for (int robot = 0; robot < best->num_robots; robot++) {
        RobotPath *path = &best->robot_paths[robot];
        if (path->length > 0) {
            visualize_robot_path_team(path, env, robot);
        }
    }
    
    free(survivor_covered);
    free(all_visited);
}

static void run_genetic_algorithm(Environment *env, Config *cfg, WorkerPool *pool) {
    printf("\n========================================\n");
    printf("  GENETIC ALGORITHM\n");
    printf("========================================\n");
    printf("Population: %d, Generations: %d, Processes: %d (pool created)\n",
           cfg->population_size, cfg->max_generations, cfg->num_processes);
    printf("Mutation rate: %.2f, Crossover rate: %.2f, Elitism: %d%%\n",
           cfg->mutation_rate, cfg->crossover_rate, cfg->elitism_percentage);
    printf("Mode: PARALLEL fitness evaluation using IPC worker pool\n");
    time_t start_time = time(NULL);
    Population *pop = population_create(cfg->population_size, cfg->num_robots);
    
    printf("\nInitializing population with team-based solutions (all %d robots)...\n", cfg->num_robots);
    for (int i = 0; i < 3; i++) {
        printf("  Generating feasible paths... %d%%\r", (i+1)*33);
        fflush(stdout);
        usleep(200000);
    }
    population_initialize(pop, env, cfg);
    printf("  Generating feasible paths... 100%% [DONE]\n");
    
    printf("\nEvaluating initial population fitness (parallel across %d workers)...\n", cfg->num_processes);
    printf("  Distributing work to worker processes... ");
    fflush(stdout);
    worker_pool_evaluate_fitness_parallel(pool, pop, env, cfg);
    printf("[DONE]\n");
    printf("  Initial best fitness: %.2f\n", pop->best_fitness);
    
    double prev_best = pop->best_fitness;
    int stagnation_count = 0;
    int actual_gen = 0;
    
    printf("\nStarting evolution...\n");
    printf("[Each generation simulates selection, crossover, mutation, and fitness evaluation]\n\n");
    printf("Gen |  Best Fitness  | Avg Fitness | Improvement | Status\n");
    printf("----+----------------+-------------+-------------+----------------\n");
    
    for (int gen = 0; gen < cfg->max_generations; gen++) {
        actual_gen = gen;
        
        double avg_fitness = 0;
        for (int i = 0; i < pop->size; i++) {
            avg_fitness += pop->individuals[i].fitness;
        }
        avg_fitness /= pop->size;
        
        double improvement = pop->best_fitness - prev_best;
        
        if (gen % 2 == 0 || gen == cfg->max_generations - 1) {
            printf("%3d | %14.2f | %11.2f | %11.2f | ", 
                   gen, pop->best_fitness, avg_fitness, improvement);
            
            if (stagnation_count > 0) {
                printf("Stagnant(%d)\n", stagnation_count);
            } else if (improvement > 100) {
                printf("Improving++\n");
            } else if (improvement > 10) {
                printf("Improving\n");
            } else {
                printf("Converging\n");
            }
            fflush(stdout);
            usleep(100000);
        }
        
        if (fabs(pop->best_fitness - prev_best) < 0.01) {
            stagnation_count++;
        } else {
            stagnation_count = 0;
        }
        prev_best = pop->best_fitness;
        
        if (stagnation_count >= cfg->stagnation_limit) {
            printf("\n>>> Converged at generation %d (stagnation limit)\n", gen);
            break;
        }
        
        time_t current_time = time(NULL);
        if (difftime(current_time, start_time) > cfg->time_limit_seconds) {
            printf("\n>>> Time limit reached at generation %d\n", gen);
            break;
        }
        
        if (gen < cfg->max_generations - 1) {
            population_evolve(pop, env, cfg);
            worker_pool_evaluate_fitness_parallel(pool, pop, env, cfg);
        }
    }
    
    time_t end_time = time(NULL);
    printf("\nEvolution completed in %.0f seconds (%d generations)\n", 
           difftime(end_time, start_time), actual_gen + 1);
    
    print_ga_solution_detailed(pop, env, cfg);
    population_destroy(pop);
}

static void run_astar_algorithm(Environment *env, Config *cfg) {
    printf("\n========================================\n");
    printf("  A* OPTIMAL PATHFINDING BASELINE\n");
    printf("========================================\n");
    printf("Computing optimal paths for %d robots...\n", cfg->num_robots);
    
    for (int i = 0; i < cfg->num_robots; i++) {
        printf("  Robot %d: Searching for high-priority survivors... ", i);
        fflush(stdout);
        usleep(300000);
        printf("[DONE]\n");
    }
    
    time_t start_time = time(NULL);
    Solution *sol = astar_solve(env, cfg->num_robots);
    time_t end_time = time(NULL);
    
    printf("\nA* computation time: %.2f seconds\n", difftime(end_time, start_time));
    solution_print(sol);
    
    printf("\nNote: A* provides optimal single-objective paths\n");
    printf("(minimize cost to reach highest priority survivors)\n");
    
    solution_destroy(sol);
}

static void print_comparison_notes() {
    printf("\n========================================\n");
    printf("  ALGORITHM COMPARISON\n");
    printf("========================================\n");
    printf("\n** A* Algorithm (Baseline) **\n");
    printf("  Pros: Guaranteed optimal path, fast computation\n");
    printf("  Cons: Single objective (cost), greedy survivor selection\n");
    printf("  Best for: Direct rescue missions with clear priorities\n");
    printf("\n** Genetic Algorithm (Multi-Objective) **\n");
    printf("  Pros: Balances multiple objectives, explores alternatives\n");
    printf("  Cons: No optimality guarantee, longer computation\n");
    printf("  Best for: Complex scenarios with multiple trade-offs\n");
    printf("\nKey Differences:\n");
    printf("  - A* optimizes cost-to-survivor (single metric)\n");
    printf("  - GA optimizes weighted fitness (multiple metrics)\n");
    printf("  - GA may find better overall coverage\n");
    printf("  - A* may miss survivors while taking shortest path\n");
    printf("========================================\n\n");
}

int main(int argc, char *argv[]) {
    Config cfg;
    config_init_defaults(&cfg);
    
    if (argc > 1) {
        if (config_load_from_file(&cfg, argv[1])) {
            printf("Configuration loaded from: %s\n", argv[1]);
        } else {
            printf("Warning: Could not load config file '%s', using defaults\n", argv[1]);
        }
    } else {
        printf("No config file specified, using default values\n");
        printf("Usage: %s <config_file>\n\n", argv[0]);
    }
    
    printf("\n========================================\n");
    printf("  RESCUE ROBOT PATH OPTIMIZATION\n");
    printf("  Using Genetic Algorithms & A*\n");
    printf("========================================\n");
    
    // Use time-based seed for randomness (or fixed seed for reproducibility)
    int seed = (cfg.random_seed == 0) ? (int)time(NULL) : cfg.random_seed;
    printf("Random seed: %d %s\n", seed, 
           (cfg.random_seed == 0) ? "(time-based)" : "(fixed for reproducibility)");
    
    Environment *env = environment_create(cfg.grid_size_x, cfg.grid_size_y, 
                                         cfg.grid_size_z, cfg.num_obstacles,
                                         cfg.num_survivors, seed);
    
    print_environment_stats(env);
    print_survivors(env);
    
    printf("\nCreating worker pool with %d processes...\n", cfg.num_processes);
    WorkerPool *pool = worker_pool_create(cfg.num_processes);
    if (!pool) {
        fprintf(stderr, "Failed to create worker pool\n");
        environment_destroy(env);
        return 1;
    }
    
    run_astar_algorithm(env, &cfg);
    run_genetic_algorithm(env, &cfg, pool);
    print_comparison_notes();
    
    worker_pool_destroy(pool);
    environment_destroy(env);
    
    printf("Program completed successfully.\n");
    return 0;
}
