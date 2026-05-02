#include "astar.h"
#include <stdlib.h>
#include <string.h>
#include <float.h>
#include <stdio.h>

typedef struct PQNode {
    Position pos;
    double f_score;
    struct PQNode *next;
} PQNode;

typedef struct {
    PQNode *head;
} PriorityQueue;

static void pq_init(PriorityQueue *pq) {
    pq->head = NULL;
}

static void pq_push(PriorityQueue *pq, Position pos, double f_score) {
    PQNode *node = malloc(sizeof(PQNode));
    node->pos = pos;
    node->f_score = f_score;
    node->next = NULL;
    
    if (!pq->head || f_score < pq->head->f_score) {
        node->next = pq->head;
        pq->head = node;
    } else {
        PQNode *current = pq->head;
        while (current->next && current->next->f_score <= f_score) {
            current = current->next;
        }
        node->next = current->next;
        current->next = node;
    }
}

static int pq_pop(PriorityQueue *pq, Position *pos) {
    if (!pq->head) return 0;
    
    PQNode *node = pq->head;
    *pos = node->pos;
    pq->head = node->next;
    free(node);
    return 1;
}

static void pq_clear(PriorityQueue *pq) {
    while (pq->head) {
        PQNode *node = pq->head;
        pq->head = node->next;
        free(node);
    }
}

static int pos_equal(Position p1, Position p2) {
    return p1.x == p2.x && p1.y == p2.y && p1.z == p2.z;
}

static int pos_to_index(Position pos, int size_x __attribute__((unused)), int size_y, int size_z) {
    return pos.x * size_y * size_z + pos.y * size_z + pos.z;
}

static Path* astar_find_path(Environment *env, Position start, Position goal) {
    int grid_size = env->size_x * env->size_y * env->size_z;
    double *g_score = malloc(grid_size * sizeof(double));
    double *f_score = malloc(grid_size * sizeof(double));
    int *came_from = malloc(grid_size * sizeof(int));
    int *in_closed = calloc(grid_size, sizeof(int));
    
    for (int i = 0; i < grid_size; i++) {
        g_score[i] = DBL_MAX;
        f_score[i] = DBL_MAX;
        came_from[i] = -1;
    }
    
    int start_idx = pos_to_index(start, env->size_x, env->size_y, env->size_z);
    g_score[start_idx] = 0;
    f_score[start_idx] = environment_manhattan_distance(start, goal);
    
    PriorityQueue pq;
    pq_init(&pq);
    pq_push(&pq, start, f_score[start_idx]);
    
    Path *result = NULL;
    Position current;
    
    while (pq_pop(&pq, &current)) {
        int current_idx = pos_to_index(current, env->size_x, env->size_y, env->size_z);
        
        if (in_closed[current_idx]) continue;
        in_closed[current_idx] = 1;
        
        if (pos_equal(current, goal)) {
            result = malloc(sizeof(Path));
            result->positions = malloc(MAX_PATH_LENGTH * sizeof(Position));
            result->length = 0;
            result->cost = g_score[current_idx];
            
            int idx = current_idx;
            while (idx != -1 && result->length < MAX_PATH_LENGTH) {
                int z = idx % env->size_z;
                int y = (idx / env->size_z) % env->size_y;
                int x = idx / (env->size_z * env->size_y);
                result->positions[result->length++] = (Position){x, y, z};
                idx = came_from[idx];
            }
            
            for (int i = 0; i < result->length / 2; i++) {
                Position temp = result->positions[i];
                result->positions[i] = result->positions[result->length - 1 - i];
                result->positions[result->length - 1 - i] = temp;
            }
            break;
        }
        
        Position neighbors[6];
        int num_neighbors = environment_get_neighbors(env, current, neighbors);
        
        for (int i = 0; i < num_neighbors; i++) {
            Position neighbor = neighbors[i];
            int neighbor_idx = pos_to_index(neighbor, env->size_x, env->size_y, env->size_z);
            
            if (in_closed[neighbor_idx]) continue;
            
            double tentative_g = g_score[current_idx] + 1.0 + 
                                environment_get_risk_score(env, neighbor) * 5.0;
            
            if (tentative_g < g_score[neighbor_idx]) {
                came_from[neighbor_idx] = current_idx;
                g_score[neighbor_idx] = tentative_g;
                f_score[neighbor_idx] = tentative_g + environment_manhattan_distance(neighbor, goal);
                pq_push(&pq, neighbor, f_score[neighbor_idx]);
            }
        }
    }
    
    pq_clear(&pq);
    free(g_score);
    free(f_score);
    free(came_from);
    free(in_closed);
    
    return result;
}

Solution* astar_solve(Environment *env, int num_robots) {
    Solution *sol = malloc(sizeof(Solution));
    sol->paths = malloc(num_robots * sizeof(Path));
    sol->num_paths = 0;
    sol->total_cost = 0;
    sol->survivors_covered = 0;
    
    int *covered = calloc(env->num_survivors, sizeof(int));
    
    for (int robot = 0; robot < num_robots && robot < env->num_entry_points; robot++) {
        Position current_pos = env->entry_points[robot % env->num_entry_points];
        
        Path combined_path;
        combined_path.positions = malloc(MAX_PATH_LENGTH * sizeof(Position));
        combined_path.length = 0;
        combined_path.cost = 0;
        combined_path.robot_id = robot;
        
        combined_path.positions[combined_path.length++] = current_pos;
        
        int survivors_for_this_robot = 0;
        int max_survivors_per_robot = (env->num_survivors + num_robots - 1) / num_robots;
        
        while (survivors_for_this_robot < max_survivors_per_robot) {
            int nearest_survivor = -1;
            int nearest_dist = 999999;
            
            for (int i = 0; i < env->num_survivors; i++) {
                if (!covered[i]) {
                    int dist = environment_manhattan_distance(current_pos, env->survivors[i].pos);
                    if (dist < nearest_dist || 
                        (dist == nearest_dist && env->survivors[i].priority > env->survivors[nearest_survivor].priority)) {
                        nearest_dist = dist;
                        nearest_survivor = i;
                    }
                }
            }
            
            if (nearest_survivor == -1) break;
            
            Position goal = env->survivors[nearest_survivor].pos;
            Path *segment = astar_find_path(env, current_pos, goal);
            
            if (segment && combined_path.length + segment->length < MAX_PATH_LENGTH) {
                for (int i = 1; i < segment->length; i++) {
                    combined_path.positions[combined_path.length++] = segment->positions[i];
                }
                combined_path.cost += segment->cost;
                covered[nearest_survivor] = 1;
                sol->survivors_covered++;
                survivors_for_this_robot++;
                current_pos = goal;
                free(segment->positions);
                free(segment);
            } else {
                if (segment) {
                    free(segment->positions);
                    free(segment);
                }
                break;
            }
        }
        
        if (combined_path.length > 1) {
            sol->paths[sol->num_paths] = combined_path;
            sol->total_cost += combined_path.cost;
            sol->num_paths++;
        } else {
            free(combined_path.positions);
        }
    }
    
    free(covered);
    return sol;
}

void solution_destroy(Solution *sol) {
    for (int i = 0; i < sol->num_paths; i++) {
        free(sol->paths[i].positions);
    }
    free(sol->paths);
    free(sol);
}

void solution_print(Solution *sol) {
    printf("\n=== A* Solution ===\n");
    printf("Survivors covered: %d\n", sol->survivors_covered);
    printf("Total cost: %.2f\n", sol->total_cost);
    printf("Number of robot paths: %d\n", sol->num_paths);
    
    for (int i = 0; i < sol->num_paths; i++) {
        printf("\nRobot %d path (length %d steps):\n", sol->paths[i].robot_id, sol->paths[i].length);
        printf("  Start: (%d,%d,%d)\n", 
               sol->paths[i].positions[0].x,
               sol->paths[i].positions[0].y,
               sol->paths[i].positions[0].z);
        printf("  End:   (%d,%d,%d)\n", 
               sol->paths[i].positions[sol->paths[i].length-1].x,
               sol->paths[i].positions[sol->paths[i].length-1].y,
               sol->paths[i].positions[sol->paths[i].length-1].z);
        printf("  Cost: %.2f\n", sol->paths[i].cost);
    }
}
