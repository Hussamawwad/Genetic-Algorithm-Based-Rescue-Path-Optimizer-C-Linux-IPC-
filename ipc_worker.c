#define _DEFAULT_SOURCE
#include "ipc_worker.h"
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <sys/wait.h>
#include <sys/shm.h>
#include <sys/ipc.h>
#include <stdio.h>
#include <signal.h>

typedef struct {
    Population pop_data;
    Chromosome individuals[1000];
    int env_size_x;
    int env_size_y;
    int env_size_z;
    uint8_t env_grid[20 * 20 * 5];
    Survivor env_survivors[MAX_SURVIVORS];
    int env_num_survivors;
    Config cfg_data;
    int task_ready[MAX_WORKERS];
    WorkerTask tasks[MAX_WORKERS];
    double fitness_results[1000];
} SharedData;

static double calculate_fitness_worker(Chromosome *chromo, SharedData *shared) {
    int size_x = shared->env_size_x;
    int size_y = shared->env_size_y;
    int size_z = shared->env_size_z;
    
    int *visited = calloc(size_x * size_y * size_z, sizeof(int));
    int *survivor_found = calloc(shared->env_num_survivors, sizeof(int));
    
    int survivors_reached = 0;
    int cells_covered = 0;
    double total_risk = 0;
    double path_length = 0;
    
    for (int r = 0; r < chromo->num_robots; r++) {
        RobotPath *path = &chromo->robot_paths[r];
        path_length += path->length;
        
        for (int i = 0; i < path->length; i++) {
            int gene = path->genes[i];
            int z = gene % size_z;
            int y = (gene / size_z) % size_y;
            int x = gene / (size_z * size_y);
            
            int idx = x * size_y * size_z + y * size_z + z;
            
            if (!visited[idx]) {
                visited[idx] = 1;
                cells_covered++;
            }
            
            int risk_count = 0;
            for (int dx = -1; dx <= 1; dx++) {
                for (int dy = -1; dy <= 1; dy++) {
                    for (int dz = -1; dz <= 1; dz++) {
                        int nx = x + dx;
                        int ny = y + dy;
                        int nz = z + dz;
                        
                        if (nx >= 0 && nx < size_x && ny >= 0 && ny < size_y && 
                            nz >= 0 && nz < size_z) {
                            int nidx = nx * size_y * size_z + ny * size_z + nz;
                            if (shared->env_grid[nidx] == 1) {
                                risk_count++;
                            }
                        }
                    }
                }
            }
            total_risk += risk_count / 26.0;
            
            for (int s = 0; s < shared->env_num_survivors; s++) {
                if (!survivor_found[s]) {
                    Survivor surv = shared->env_survivors[s];
                    if (x == surv.pos.x && y == surv.pos.y && z == surv.pos.z) {
                        survivors_reached++;
                        survivor_found[s] = 1;
                    }
                }
            }
        }
    }
    
    free(visited);
    free(survivor_found);
    
    double fitness = shared->cfg_data.weight_survivors * survivors_reached +
                     shared->cfg_data.weight_coverage * cells_covered -
                     shared->cfg_data.weight_length * path_length -
                     shared->cfg_data.weight_risk * total_risk;
    
    return fitness;
}

static void worker_process(int worker_id, int pipe_read, int pipe_write, void *shared_mem) {
    SharedData *data = (SharedData*)shared_mem;
    
    while (1) {
        char cmd;
        ssize_t n = read(pipe_read, &cmd, 1);
        if (n <= 0) break;
        
        if (cmd == 'E') {
            // Wait for task to be ready
            while (!data->task_ready[worker_id]) {
                usleep(1000);
            }
            
            WorkerTask task = data->tasks[worker_id];
            
            // Process assigned chromosomes
            for (int i = task.start_idx; i < task.end_idx; i++) {
                data->fitness_results[i] = calculate_fitness_worker(&data->individuals[i], data);
            }
            
            // Reset ready flag BEFORE signaling done to prevent race condition
            data->task_ready[worker_id] = 0;
            
            // Signal completion
            char done = 'D';
            if (write(pipe_write, &done, 1) < 0) {
                perror("Worker write failed");
            }
        } else if (cmd == 'Q') {
            break;
        }
    }
    
    exit(0);
}

WorkerPool* worker_pool_create(int num_workers) {
    if (num_workers > MAX_WORKERS) num_workers = MAX_WORKERS;
    
    WorkerPool *pool = malloc(sizeof(WorkerPool));
    pool->num_workers = num_workers;
    
    pool->shm_id = shmget(IPC_PRIVATE, sizeof(SharedData), IPC_CREAT | 0666);
    if (pool->shm_id < 0) {
        perror("shmget failed");
        free(pool);
        return NULL;
    }
    
    pool->shared_memory = shmat(pool->shm_id, NULL, 0);
    if (pool->shared_memory == (void*)-1) {
        perror("shmat failed");
        shmctl(pool->shm_id, IPC_RMID, NULL);
        free(pool);
        return NULL;
    }
    
    SharedData *data = (SharedData*)pool->shared_memory;
    memset(data, 0, sizeof(SharedData));
    
    for (int i = 0; i < num_workers; i++) {
        if (pipe(pool->pipes_to_worker[i]) < 0 || pipe(pool->pipes_from_worker[i]) < 0) {
            perror("pipe failed");
            worker_pool_destroy(pool);
            return NULL;
        }
        
        pid_t pid = fork();
        if (pid < 0) {
            perror("fork failed");
            worker_pool_destroy(pool);
            return NULL;
        }
        
        if (pid == 0) {
            close(pool->pipes_to_worker[i][1]);
            close(pool->pipes_from_worker[i][0]);
            
            worker_process(i, pool->pipes_to_worker[i][0], 
                          pool->pipes_from_worker[i][1], pool->shared_memory);
        }
        
        pool->pids[i] = pid;
        close(pool->pipes_to_worker[i][0]);
        close(pool->pipes_from_worker[i][1]);
    }
    
    return pool;
}

void worker_pool_destroy(WorkerPool *pool) {
    if (!pool) return;
    
    for (int i = 0; i < pool->num_workers; i++) {
        if (pool->pids[i] > 0) {
            char cmd = 'Q';
            if (write(pool->pipes_to_worker[i][1], &cmd, 1) < 0) {
                perror("Failed to send quit command");
            }
            close(pool->pipes_to_worker[i][1]);
            close(pool->pipes_from_worker[i][0]);
            
            waitpid(pool->pids[i], NULL, 0);
        }
    }
    
    if (pool->shared_memory) {
        shmdt(pool->shared_memory);
    }
    if (pool->shm_id >= 0) {
        shmctl(pool->shm_id, IPC_RMID, NULL);
    }
    
    free(pool);
}

void worker_pool_evaluate_fitness_parallel(WorkerPool *pool, Population *pop, 
                                           Environment *env, Config *cfg) {
    SharedData *data = (SharedData*)pool->shared_memory;
    
    // Copy population data to shared memory
    memcpy(data->individuals, pop->individuals, pop->size * sizeof(Chromosome));
    data->pop_data = *pop;
    
    // Copy environment data
    data->env_size_x = env->size_x;
    data->env_size_y = env->size_y;
    data->env_size_z = env->size_z;
    data->env_num_survivors = env->num_survivors;
    
    for (int x = 0; x < env->size_x; x++) {
        for (int y = 0; y < env->size_y; y++) {
            for (int z = 0; z < env->size_z; z++) {
                int idx = x * env->size_y * env->size_z + y * env->size_z + z;
                data->env_grid[idx] = env->grid[x][y][z];
            }
        }
    }
    
    memcpy(data->env_survivors, env->survivors, env->num_survivors * sizeof(Survivor));
    data->cfg_data = *cfg;
    
    // Distribute work among workers
    int chunk_size = (pop->size + pool->num_workers - 1) / pool->num_workers;
    
    // First, reset all task_ready flags
    for (int i = 0; i < pool->num_workers; i++) {
        data->task_ready[i] = 0;
    }
    
    // Setup tasks
    for (int i = 0; i < pool->num_workers; i++) {
        int start = i * chunk_size;
        int end = start + chunk_size;
        if (end > pop->size) end = pop->size;
        
        data->tasks[i].start_idx = start;
        data->tasks[i].end_idx = end;
        data->tasks[i].worker_id = i;
    }
    
    // Now set all tasks ready (workers will see this)
    for (int i = 0; i < pool->num_workers; i++) {
        data->task_ready[i] = 1;
    }
    
    // Send evaluation command to all workers
    for (int i = 0; i < pool->num_workers; i++) {
        char cmd = 'E';
        ssize_t written = write(pool->pipes_to_worker[i][1], &cmd, 1);
        if (written != 1) {
            perror("Write to worker failed");
        }
    }
    
    // Wait for all workers to complete
    for (int i = 0; i < pool->num_workers; i++) {
        char response;
        ssize_t nread = read(pool->pipes_from_worker[i][0], &response, 1);
        if (nread != 1) {
            perror("Read from worker failed");
        }
    }
    
    // Update population with computed fitness values
    pop->best_fitness = -1e9;
    pop->best_index = 0;
    
    for (int i = 0; i < pop->size; i++) {
        pop->individuals[i].fitness = data->fitness_results[i];
        
        if (pop->individuals[i].fitness > pop->best_fitness) {
            pop->best_fitness = pop->individuals[i].fitness;
            pop->best_index = i;
        }
    }
}
