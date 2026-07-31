// LogiChain Planner
// Smart supply chain planner: task scheduling via Topological Sort,
// cheapest single-source routing via Bellman-Ford, and a global
// routing table via Floyd-Warshall.
//
// Usage:
//   ./logichain tasks.txt routes.txt
//
// tasks.txt format:
//   <num_tasks>
//   <task_name_1>
//   ...
//   <num_dependencies>
//   <task_a> <task_b>      // task_a must happen before task_b
//
// routes.txt format:
//   <num_warehouses>
//   <warehouse_name_1>
//   ...
//   <num_routes>
//   <from> <to> <cost>     // cost can be negative (discount)
//   <source_warehouse_for_bellman_ford>

#include <iostream>
#include <fstream>
#include <sstream>
#include <unordered_map>
#include "graph.hpp"

static std::unordered_map<std::string, int> nameToId;

static Graph readTasks(const std::string& path) {
    std::ifstream in(path);
    if (!in) throw std::runtime_error("Cannot open " + path);

    int numTasks;
    in >> numTasks;
    Graph g(numTasks);
    for (int i = 0; i < numTasks; i++) {
        in >> g.names[i];
    }

    int numDeps;
    in >> numDeps;
    for (int i = 0; i < numDeps; i++) {
        std::string a, b;
        in >> a >> b;
        int ua = -1, ub = -1;
        for (int j = 0; j < numTasks; j++) {
            if (g.names[j] == a) ua = j;
            if (g.names[j] == b) ub = j;
        }
        if (ua == -1 || ub == -1)
            throw std::runtime_error("Unknown task in dependency: " + a + " -> " + b);
        g.addEdge(ua, ub, 1);
    }
    return g;
}

static Graph readRoutes(const std::string& path, std::string& sourceOut) {
    std::ifstream in(path);
    if (!in) throw std::runtime_error("Cannot open " + path);

    int numWarehouses;
    in >> numWarehouses;
    Graph g(numWarehouses);
    nameToId.clear();
    for (int i = 0; i < numWarehouses; i++) {
        in >> g.names[i];
        nameToId[g.names[i]] = i;
    }

    int numRoutes;
    in >> numRoutes;
    for (int i = 0; i < numRoutes; i++) {
        std::string a, b;
        long long w;
        in >> a >> b >> w;
        if (!nameToId.count(a) || !nameToId.count(b))
            throw std::runtime_error("Unknown warehouse in route: " + a + " -> " + b);
        g.addEdge(nameToId[a], nameToId[b], w);
    }

    in >> sourceOut;
    return g;
}

static void printTaskSchedule(const Graph& g) {
    std::cout << "\n=== Warehouse Task Schedule (Topological Sort) ===\n";
    auto [order, isDAG] = g.topoSort();
    if (!isDAG) {
        std::cout << "ERROR: Cycle detected in task dependencies. "
                     "Schedule is invalid — cannot resolve execution order.\n";
        return;
    }
    std::cout << "Valid execution order:\n";
    for (int i = 0; i < (int)order.size(); i++) {
        std::cout << "  " << (i + 1) << ". " << g.names[order[i]] << "\n";
    }
}

static void printBellmanFord(const Graph& g, const std::string& source) {
    std::cout << "\n=== Cheapest Routes from \"" << source << "\" (Bellman-Ford) ===\n";
    if (!nameToId.count(source)) {
        std::cout << "ERROR: Unknown source warehouse.\n";
        return;
    }
    auto result = g.bellmanFord(nameToId[source]);
    if (result.hasNegativeCycle) {
        std::cout << "ERROR: Negative cost cycle detected in route network. "
                     "Routing costs are not well-defined.\n";
        return;
    }
    for (int i = 0; i < g.n; i++) {
        std::cout << "  " << source << " -> " << g.names[i] << " : ";
        if (result.dist[i] >= INF) std::cout << "unreachable\n";
        else std::cout << result.dist[i] << "\n";
    }
}

static void printFloydWarshall(const Graph& g) {
    std::cout << "\n=== Global Routing Table (Floyd-Warshall) ===\n";
    auto result = g.floydWarshall();
    if (result.hasNegativeCycle) {
        std::cout << "ERROR: Negative cost cycle detected. Global routing table is invalid.\n";
        return;
    }
    std::cout << "\t";
    for (int j = 0; j < g.n; j++) std::cout << g.names[j] << "\t";
    std::cout << "\n";
    for (int i = 0; i < g.n; i++) {
        std::cout << g.names[i] << "\t";
        for (int j = 0; j < g.n; j++) {
            if (result.dist[i][j] >= INF) std::cout << "INF\t";
            else std::cout << result.dist[i][j] << "\t";
        }
        std::cout << "\n";
    }
}

int main(int argc, char** argv) {
    if (argc != 3) {
        std::cerr << "Usage: " << argv[0] << " <tasks_file> <routes_file>\n";
        return 1;
    }

    try {
        Graph taskGraph = readTasks(argv[1]);
        printTaskSchedule(taskGraph);

        std::string source;
        Graph routeGraph = readRoutes(argv[2], source);
        printBellmanFord(routeGraph, source);
        printFloydWarshall(routeGraph);
    } catch (std::exception& e) {
        std::cerr << "Error: " << e.what() << "\n";
        return 1;
    }

    return 0;
}
