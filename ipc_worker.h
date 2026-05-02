#ifndef IPC_WORKER_H
#define IPC_WORKER_H

#include "genetic.h"
#include "environment.h"
#include "config.h"
#include <sys/types.h>

#define MAX_WORKERS 16

typedef struct {
    int start_idx;
    int end_idx;
    int worker_id;
} WorkerTask;

typedef struct {
    double fitness_scores[1000];
    int completed;
} WorkerResult;

typedef struct {
    pid_t pids[MAX_WORKERS];
    int pipes_to_worker[MAX_WORKERS][2];
    int pipes_from_worker[MAX_WORKERS][2];
    int num_workers;
    int shm_id;
    void *shared_memory;
} WorkerPool;

WorkerPool* worker_pool_create(int num_workers);
void worker_pool_destroy(WorkerPool *pool);
void worker_pool_evaluate_fitness_parallel(WorkerPool *pool, Population *pop, 
                                           Environment *env, Config *cfg);

#endif
