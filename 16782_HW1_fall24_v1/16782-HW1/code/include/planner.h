#ifndef PLANNER_H
#define PLANNER_H

#include <cmath>
#include <queue>
#include <vector>
#include <unordered_map>

struct Node
{
    int x, y;
    double g, h, f;
    Node *parent;

    // Constructor
    Node(int x, int y, double g, double h, Node *parent = nullptr)
        : x(x), y(y), g(g), h(h), f(g + h), parent(parent) {}
};

struct Dij_Node
{
    int x, y;
    double g, f;
    Dij_Node *parent;

    // Constructor
    Dij_Node(int x, int y, double g, Dij_Node *parent = nullptr)
        : x(x), y(y), g(g), f(g), parent(parent) {}
};

struct pair_hash {
    std::size_t operator()(const std::pair<int, int>& pair) const {
        return std::hash<int>()(pair.first) ^ std::hash<int>()(pair.second);
    }
};

// Declare h_map so it can be accessed globally
extern std::unordered_map<std::pair<int, int>, double, pair_hash> h_map;

// Comparator for priority queue to compare f-values (min-heap)
struct CompareNode
{
    bool operator()(const Node *a, const Node *b)
    {
        return a->f > b->f; // Min-heap: smaller f comes first
    }
};

struct CompareDijNode
{
    bool operator()(const Dij_Node *a, const Dij_Node *b)
    {
        return a->f > b->f; // Min-heap: smaller f comes first
    }
};

// Heuiristic function
double heuristic_dist(int x1, int y1, int x2, int y2);

void reconstruct_path(Node *current, int *action_ptr);

void reconstruct_Dij_path(Dij_Node *current);

// Declare the plan function
void planner(
    int *map,
    int collision_thresh,
    int x_size,
    int y_size,
    int robotposeX,
    int robotposeY,
    int target_steps,
    int *target_traj,
    int targetposeX,
    int targetposeY,
    int curr_time,
    int *action_ptr);

bool backward_dijkstra(int *map,
                       int collision_thresh,
                       int x_size,
                       int y_size,
                       int robotposeX,
                       int robotposeY,
                       int target_steps,
                       int *target_traj,
                       int targetposeX,
                       int targetposeY,
                       int curr_time,
                       int *action_ptr);

#endif // PLANNER_H