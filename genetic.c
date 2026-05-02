#include "genetic.h"
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <math.h>

Population* population_create(int size, int num_robots) {
    Population *pop = malloc(sizeof(Population));
    pop->individuals = malloc(size * sizeof(Chromosome));
    pop->size = size;
    pop->best_fitness = -1e9;
    pop->best_index = 0;
    
    for (int i = 0; i < size; i++) {
        pop->individuals[i].num_robots = num_robots;
    }
    
    return pop;
}

void population_destroy(Population *pop) {
    free(pop->individuals);
    free(pop);
}

static int pos_to_gene(Position pos, int size_y, int size_z) {
    return pos.x * size_y * size_z + pos.y * size_z + pos.z;
}

static Position gene_to_pos(int gene, int size_y, int size_z) {
    Position pos;
    pos.z = gene % size_z;
    pos.y = (gene / size_z) % size_y;
    pos.x = gene / (size_z * size_y);
    return pos;
}

static void generate_robot_path(RobotPath *path, Environment *env, int robot_id, int *global_covered) {
    path->length = 0;
    
    if (env->num_entry_points == 0) return;
    
    Position current = env->entry_points[robot_id % env->num_entry_points];
    path->genes[path->length++] = pos_to_gene(current, env->size_y, env->size_z);
    
    Position target;
    int has_target = 0;
    
    for (int i = 0; i < env->num_survivors; i++) {
        if (!global_covered[i]) {
            target = env->survivors[i].pos;
            global_covered[i] = 1;
            has_target = 1;
            break;
        }
    }
    
    if (!has_target) {
        if (env->num_survivors > 0) {
            target = env->survivors[rand() % env->num_survivors].pos;
        } else {
            return;
        }
    }
    
    int steps = 0;
    int max_steps = 100 + rand() % 80;
    int survivors_found = 0;
    
    while (steps < max_steps && path->length < MAX_PATH_LENGTH - 1) {
        Position neighbors[6];
        int num_neighbors = environment_get_neighbors(env, current, neighbors);
        
        if (num_neighbors == 0) break;
        
        int best_idx = 0;
        int best_dist = environment_manhattan_distance(neighbors[0], target);
        
        for (int i = 1; i < num_neighbors; i++) {
            int dist = environment_manhattan_distance(neighbors[i], target);
            if (dist < best_dist || (dist == best_dist && rand() % 2)) {
                best_dist = dist;
                best_idx = i;
            }
        }
        
        if (rand() % 100 < 25) {
            best_idx = rand() % num_neighbors;
        }
        
        current = neighbors[best_idx];
        path->genes[path->length++] = pos_to_gene(current, env->size_y, env->size_z);
        steps++;
        
        if (current.x == target.x && current.y == target.y && current.z == target.z) {
            survivors_found++;
            if (survivors_found >= 4) break;
            
            has_target = 0;
            for (int i = 0; i < env->num_survivors; i++) {
                if (!global_covered[i] && rand() % 100 < 70) {
                    target = env->survivors[i].pos;
                    global_covered[i] = 1;
                    has_target = 1;
                    break;
                }
            }
            
            if (!has_target) break;
        }
    }
}

void population_initialize(Population *pop, Environment *env, Config *cfg) {
    for (int i = 0; i < pop->size; i++) {
        Chromosome *chromo = &pop->individuals[i];
        chromo->num_robots = cfg->num_robots;
        
        int *covered = calloc(env->num_survivors, sizeof(int));
        
        for (int r = 0; r < cfg->num_robots; r++) {
            generate_robot_path(&chromo->robot_paths[r], env, r, covered);
        }
        
        free(covered);
    }
}

static double calculate_team_fitness(Chromosome *chromo, Environment *env, Config *cfg) {
    int *survivor_reached = calloc(env->num_survivors, sizeof(int));
    int *cells_visited = calloc(env->size_x * env->size_y * env->size_z, sizeof(int));
    
    int total_survivors = 0;
    int total_coverage = 0;
    double total_length = 0;
    double total_risk = 0;
    
    for (int r = 0; r < chromo->num_robots; r++) {
        RobotPath *path = &chromo->robot_paths[r];
        
        for (int i = 0; i < path->length; i++) {
            Position pos = gene_to_pos(path->genes[i], env->size_y, env->size_z);
            int idx = pos_to_gene(pos, env->size_y, env->size_z);
            
            if (!cells_visited[idx]) {
                cells_visited[idx] = 1;
                total_coverage++;
            }
            
            total_risk += environment_get_risk_score(env, pos);
            
            for (int s = 0; s < env->num_survivors; s++) {
                if (!survivor_reached[s]) {
                    Survivor surv = env->survivors[s];
                    if (pos.x == surv.pos.x && pos.y == surv.pos.y && pos.z == surv.pos.z) {
                        survivor_reached[s] = 1;
                        total_survivors++;
                    }
                }
            }
        }
        
        total_length += path->length;
    }
    
    free(survivor_reached);
    free(cells_visited);
    
    double fitness = cfg->weight_survivors * total_survivors +
                     cfg->weight_coverage * total_coverage -
                     cfg->weight_length * total_length -
                     cfg->weight_risk * total_risk;
    
    return fitness;
}

void population_evaluate_fitness(Population *pop, Environment *env, Config *cfg) {
    pop->best_fitness = -1e9;
    pop->best_index = 0;
    
    for (int i = 0; i < pop->size; i++) {
        pop->individuals[i].fitness = calculate_team_fitness(&pop->individuals[i], env, cfg);
        
        if (pop->individuals[i].fitness > pop->best_fitness) {
            pop->best_fitness = pop->individuals[i].fitness;
            pop->best_index = i;
        }
    }
}

static int tournament_selection(Population *pop, Config *cfg) {
    int best_idx = rand() % pop->size;
    double best_fitness = pop->individuals[best_idx].fitness;
    
    for (int i = 1; i < cfg->tournament_size; i++) {
        int idx = rand() % pop->size;
        if (pop->individuals[idx].fitness > best_fitness) {
            best_fitness = pop->individuals[idx].fitness;
            best_idx = idx;
        }
    }
    
    return best_idx;
}

static void crossover_teams(Chromosome *parent1, Chromosome *parent2, 
                           Chromosome *child1, Chromosome *child2) {
    child1->num_robots = parent1->num_robots;
    child2->num_robots = parent2->num_robots;
    
    for (int r = 0; r < parent1->num_robots; r++) {
        RobotPath *p1_path = &parent1->robot_paths[r];
        RobotPath *p2_path = &parent2->robot_paths[r];
        RobotPath *c1_path = &child1->robot_paths[r];
        RobotPath *c2_path = &child2->robot_paths[r];
        
        int min_len = p1_path->length < p2_path->length ? p1_path->length : p2_path->length;
        
        if (min_len < 2) {
            *c1_path = *p1_path;
            *c2_path = *p2_path;
            continue;
        }
        
        int point = 1 + rand() % (min_len - 1);
        
        memcpy(c1_path->genes, p1_path->genes, point * sizeof(int));
        memcpy(c1_path->genes + point, p2_path->genes + point, 
               (p2_path->length - point) * sizeof(int));
        c1_path->length = point + (p2_path->length - point);
        
        memcpy(c2_path->genes, p2_path->genes, point * sizeof(int));
        memcpy(c2_path->genes + point, p1_path->genes + point, 
               (p1_path->length - point) * sizeof(int));
        c2_path->length = point + (p1_path->length - point);
    }
}

static void mutate_team(Chromosome *chromo, Environment *env, Config *cfg) {
    for (int r = 0; r < chromo->num_robots; r++) {
        RobotPath *path = &chromo->robot_paths[r];
        
        if (path->length < 2) continue;
        
        if ((double)rand() / RAND_MAX < cfg->mutation_rate) {
            int mut_point = rand() % path->length;
            Position pos = gene_to_pos(path->genes[mut_point], env->size_y, env->size_z);
            
            Position neighbors[6];
            int num_neighbors = environment_get_neighbors(env, pos, neighbors);
            
            if (num_neighbors > 0) {
                int new_idx = rand() % num_neighbors;
                path->genes[mut_point] = pos_to_gene(neighbors[new_idx], 
                                                     env->size_y, env->size_z);
            }
        }
        
        if ((double)rand() / RAND_MAX < cfg->mutation_rate * 0.3) {
            if (path->length > 10 && path->length < MAX_PATH_LENGTH - 10) {
                if (rand() % 2 == 0 && path->length < MAX_PATH_LENGTH - 5) {
                    int insert_point = rand() % path->length;
                    Position pos = gene_to_pos(path->genes[insert_point], 
                                              env->size_y, env->size_z);
                    Position neighbors[6];
                    int num_neighbors = environment_get_neighbors(env, pos, neighbors);
                    
                    if (num_neighbors > 0) {
                        memmove(&path->genes[insert_point + 2], 
                               &path->genes[insert_point + 1],
                               (path->length - insert_point - 1) * sizeof(int));
                        path->genes[insert_point + 1] = pos_to_gene(neighbors[rand() % num_neighbors],
                                                                     env->size_y, env->size_z);
                        path->length++;
                    }
                } else if (path->length > 5) {
                    int delete_point = 1 + rand() % (path->length - 1);
                    memmove(&path->genes[delete_point], 
                           &path->genes[delete_point + 1],
                           (path->length - delete_point - 1) * sizeof(int));
                    path->length--;
                }
            }
        }
    }
}

void population_evolve(Population *pop, Environment *env, Config *cfg) {
    int elite_count = (pop->size * cfg->elitism_percentage) / 100;
    if (elite_count < 1) elite_count = 1;
    
    Chromosome *new_pop = malloc(pop->size * sizeof(Chromosome));
    
    typedef struct {
        double fitness;
        int index;
    } FitIdx;
    
    FitIdx *sorted = malloc(pop->size * sizeof(FitIdx));
    for (int i = 0; i < pop->size; i++) {
        sorted[i].fitness = pop->individuals[i].fitness;
        sorted[i].index = i;
    }
    
    for (int i = 0; i < pop->size - 1; i++) {
        for (int j = i + 1; j < pop->size; j++) {
            if (sorted[j].fitness > sorted[i].fitness) {
                FitIdx temp = sorted[i];
                sorted[i] = sorted[j];
                sorted[j] = temp;
            }
        }
    }
    
    for (int i = 0; i < elite_count; i++) {
        new_pop[i] = pop->individuals[sorted[i].index];
    }
    free(sorted);
    
    for (int i = elite_count; i < pop->size; i += 2) {
        int parent1_idx = tournament_selection(pop, cfg);
        int parent2_idx = tournament_selection(pop, cfg);
        
        if ((double)rand() / RAND_MAX < cfg->crossover_rate && i + 1 < pop->size) {
            crossover_teams(&pop->individuals[parent1_idx], &pop->individuals[parent2_idx],
                          &new_pop[i], &new_pop[i + 1]);
        } else {
            new_pop[i] = pop->individuals[parent1_idx];
            if (i + 1 < pop->size) {
                new_pop[i + 1] = pop->individuals[parent2_idx];
            }
        }
        
        mutate_team(&new_pop[i], env, cfg);
        if (i + 1 < pop->size) {
            mutate_team(&new_pop[i + 1], env, cfg);
        }
    }
    
    memcpy(pop->individuals, new_pop, pop->size * sizeof(Chromosome));
    free(new_pop);
}

void population_print_best(Population *pop, Environment *env) {
    printf("\n=== Best GA Solution ===\n");
    Chromosome *best = &pop->individuals[pop->best_index];
    printf("Team Fitness: %.2f\n", best->fitness);
    printf("Number of robots: %d\n", best->num_robots);
    
    for (int r = 0; r < best->num_robots; r++) {
        RobotPath *path = &best->robot_paths[r];
        printf("\nRobot %d: Path length = %d\n", r, path->length);
        
        if (path->length > 0) {
            Position start = gene_to_pos(path->genes[0], env->size_y, env->size_z);
            Position end = gene_to_pos(path->genes[path->length - 1], env->size_y, env->size_z);
            printf("  Start: (%d,%d,%d)\n", start.x, start.y, start.z);
            printf("  End:   (%d,%d,%d)\n", end.x, end.y, end.z);
        }
    }
}
