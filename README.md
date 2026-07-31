# LogiChain Planner

A smart supply-chain planning tool in C++ that combines three classic graph
algorithms to solve two real logistics problems:

1. **Warehouse task scheduling** — given a set of tasks with dependencies
   (e.g. "quality check before repackaging"), compute a valid execution
   order, and detect invalid (cyclic) dependency chains.
2. **Cost-efficient routing** — given a network of warehouses and shipping
   routes (with possibly negative edge weights, e.g. bulk-shipping
   discounts), compute the cheapest route from a source warehouse to every
   other warehouse, and build a full all-pairs routing table so any
   warehouse can look up the cheapest route to any other.

## Algorithms used

| Problem | Algorithm | Why |
|---|---|---|
| Task scheduling & dependency resolution | **Topological Sort** (Kahn's algorithm) | Produces a valid execution order in O(V + E) and naturally detects cycles (a cycle means the schedule is unsatisfiable) |
| Single-source cheapest routing | **Bellman-Ford** | Handles negative edge weights (discounts) that Dijkstra can't, and detects negative cycles |
| All-pairs routing table | **Floyd-Warshall** | O(V³) dense all-pairs shortest paths, convenient for a small-to-medium warehouse network where every pair's cost is looked up repeatedly |

## Build

Requires a C++17 compiler.

```bash
g++ -std=c++17 -O2 -Wall -o logichain src/main.cpp
```

## Run

```bash
./logichain data/tasks.txt data/routes.txt
```

Sample output includes the resolved task order, cheapest-route table from
the source warehouse, and the full pairwise routing table.

To see the error-handling paths:

```bash
./logichain data/tasks_cycle.txt data/routes.txt        # cyclic task dependency
./logichain data/tasks.txt data/routes_negcycle.txt      # negative cost cycle
```

## Input file formats

**Tasks file** (`tasks.txt`):
```
<num_tasks>
<task_name_1>
...
<num_dependencies>
<task_a> <task_b>      # task_a must complete before task_b
...
```

**Routes file** (`routes.txt`):
```
<num_warehouses>
<warehouse_name_1>
...
<num_routes>
<from> <to> <cost>     # cost may be negative
...
<source_warehouse>     # used for the Bellman-Ford run
```

## Project structure

```
src/
  graph.hpp   - Graph class: topoSort(), bellmanFord(), floydWarshall()
  main.cpp    - CLI driver: parses input files, prints results
data/
  tasks.txt, routes.txt              - example valid inputs
  tasks_cycle.txt                    - example with a cyclic dependency
  routes_negcycle.txt                - example with a negative cost cycle
```

## Status

This is a coursework/portfolio project built to practice classic graph
algorithms in a logistics-planning context. It is not connected to any
real supply-chain system.
