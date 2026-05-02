# Genetic-Algorithm-Based-Rescue-Path-Optimizer-C-Linux-IPC-
## Overview
This project implements a genetic algorithm-based system for optimizing rescue operations in a collapsed building scenario. The system models the environment as a 3D grid and computes efficient paths for multiple rescue robots to reach trapped survivors.

The solution leverages multi-processing and inter-process communication (IPC) in Linux to parallelize fitness evaluation and accelerate the evolution process.

---

## Problem Description
In disaster scenarios, rapid and efficient rescue planning is critical. This project simulates a collapsed building where:

- The environment is represented as a 3D grid
- Obstacles represent debris
- Accessible cells may contain survivors (detected via sensors)

The goal is to:
- Maximize the number of survivors reached
- Maximize coverage of the environment
- Minimize travel time, path length, and risk
- Avoid collisions between rescue paths

---

## Features
- 3D grid-based environment modeling
- Multi-robot path planning simulation
- Genetic Algorithm implementation:
  - Chromosome representation as paths
  - Fitness-based evaluation
  - Tournament selection
  - Crossover and mutation
  - Elitism (top solutions preserved)
- Parallel fitness evaluation using multi-processing
- IPC mechanisms:
  - Pipes
  - Signals / FIFOs (depending on implementation)
- Configurable parameters via input file:
  - Population size
  - Number of generations
  - Elitism percentage
- Collision detection and risk-aware path evaluation

---

## Tech Stack
- **Language:** C  
- **Platform:** Linux  

### Concepts Used
- Genetic Algorithms (GA)
- Multi-processing (`fork`)
- Inter-process communication (IPC)
- Parallel computation
- Path optimization
- Grid-based simulation

---

## System Architecture


Main Process
│
├── Generates initial population
│
├── Distributes chromosomes to child processes
│
├── Child Processes:
│ → Evaluate fitness (coverage, survivors, risk)
│
├── Collects results via IPC
│
├── Applies selection, crossover, mutation
│
└── Iterates over generations


---

## Genetic Algorithm Design

### Chromosome Representation
- Each chromosome represents a path as a sequence of grid coordinates

### Fitness Function
The fitness function balances multiple objectives:


f = w1 * survivors + w2 * coverage - w3 * path_length - w4 * risk


### Operators
- **Selection:** Tournament selection
- **Crossover:** Exchange path segments between parents
- **Mutation:** Random path modifications
- **Elitism:** Top solutions preserved (user-defined percentage)

---

## How to Run

### Compile
```bash
gcc -o rescue main.c -lm
Run
./rescue config.txt

config.txt contains parameters such as population size, generations, and weights.

Example Workflow
1. Initialize population (random paths)
2. Evaluate fitness in parallel
3. Select best candidates
4. Apply crossover and mutation
5. Repeat for multiple generations
6. Output optimized rescue paths
Output
Optimized paths for rescue robots
Paths prioritize:
Maximum survivor reach
Minimum travel time
Reduced risk and collisions
Performance

Parallel evaluation significantly improves execution time by distributing fitness computation across multiple processes.

Design Decisions
Used multi-processing to parallelize fitness evaluation (computational bottleneck)
Applied IPC mechanisms for efficient communication between processes
Used elitism to preserve high-quality solutions across generations
Modeled environment as a grid for simplicity and scalability
Future Improvements
Real-time dynamic environment updates
Visualization of paths (2D/3D)
Hybrid GA + heuristic search (A*)
Thread-based optimization (pthreads)
GPU acceleration
