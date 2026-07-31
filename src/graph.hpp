#pragma once
#include <vector>
#include <queue>
#include <string>
#include <limits>
#include <stdexcept>

const long long INF = std::numeric_limits<long long>::max() / 2;

struct Edge {
    int to;
    long long weight;
};

class Graph {
public:
    int n; // number of nodes
    std::vector<std::string> names;      // node id -> name
    std::vector<std::vector<Edge>> adj;  // adjacency list

    explicit Graph(int n) : n(n), names(n), adj(n) {}

    void addEdge(int u, int v, long long w) {
        adj[u].push_back({v, w});
    }

    // ---------- Topological Sort (Kahn's algorithm) ----------
    // Used for warehouse task scheduling / dependency resolution.
    // Returns {order, isDAG}. If isDAG is false, a cycle was detected
    // and the schedule is invalid.
    std::pair<std::vector<int>, bool> topoSort() const {
        std::vector<int> indeg(n, 0);
        for (int u = 0; u < n; u++)
            for (auto& e : adj[u]) indeg[e.to]++;

        std::queue<int> q;
        for (int i = 0; i < n; i++)
            if (indeg[i] == 0) q.push(i);

        std::vector<int> order;
        order.reserve(n);
        while (!q.empty()) {
            int u = q.front(); q.pop();
            order.push_back(u);
            for (auto& e : adj[u]) {
                if (--indeg[e.to] == 0) q.push(e.to);
            }
        }

        bool isDAG = (int)order.size() == n;
        return {order, isDAG};
    }

    // ---------- Bellman-Ford ----------
    // Single-source shortest path, handles negative edge weights
    // (e.g. bulk-shipping discounts). Detects negative cycles.
    struct BellmanFordResult {
        std::vector<long long> dist;
        bool hasNegativeCycle;
    };

    BellmanFordResult bellmanFord(int src) const {
        std::vector<long long> dist(n, INF);
        dist[src] = 0;

        for (int i = 0; i < n - 1; i++) {
            bool updated = false;
            for (int u = 0; u < n; u++) {
                if (dist[u] == INF) continue;
                for (auto& e : adj[u]) {
                    if (dist[u] + e.weight < dist[e.to]) {
                        dist[e.to] = dist[u] + e.weight;
                        updated = true;
                    }
                }
            }
            if (!updated) break; // early exit, converged
        }

        // One more pass to detect negative cycles reachable from src
        bool hasNegCycle = false;
        for (int u = 0; u < n; u++) {
            if (dist[u] == INF) continue;
            for (auto& e : adj[u]) {
                if (dist[u] + e.weight < dist[e.to]) {
                    hasNegCycle = true;
                    break;
                }
            }
            if (hasNegCycle) break;
        }

        return {dist, hasNegCycle};
    }

    // ---------- Floyd-Warshall ----------
    // All-pairs shortest paths, used for the global routing table
    // so any warehouse can look up the cheapest route to any other.
    struct FloydWarshallResult {
        std::vector<std::vector<long long>> dist;
        bool hasNegativeCycle;
    };

    FloydWarshallResult floydWarshall() const {
        std::vector<std::vector<long long>> dist(n, std::vector<long long>(n, INF));
        for (int i = 0; i < n; i++) dist[i][i] = 0;
        for (int u = 0; u < n; u++)
            for (auto& e : adj[u])
                dist[u][e.to] = std::min(dist[u][e.to], e.weight);

        for (int k = 0; k < n; k++)
            for (int i = 0; i < n; i++) {
                if (dist[i][k] == INF) continue;
                for (int j = 0; j < n; j++) {
                    if (dist[k][j] == INF) continue;
                    if (dist[i][k] + dist[k][j] < dist[i][j])
                        dist[i][j] = dist[i][k] + dist[k][j];
                }
            }

        bool hasNegCycle = false;
        for (int i = 0; i < n; i++)
            if (dist[i][i] < 0) hasNegCycle = true;

        return {dist, hasNegCycle};
    }
};
