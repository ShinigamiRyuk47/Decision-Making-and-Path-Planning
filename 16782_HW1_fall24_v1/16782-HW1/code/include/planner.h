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

struct pair_hash {
    std::size_t operator()(const std::pair<int, int>& pair) const {
        return std::hash<int>()(pair.first) ^ std::hash<int>()(pair.second);
    }
};

// Comparator for priority queue to compare f-values (min-heap)
struct CompareNode
{
    bool operator()(const Node *a, const Node *b)
    {
        return a->f > b->f; // Min-heap: smaller f comes first
    }
};

// Heuiristic function
double heuristic_dist(int x1, int y1, int x2, int y2);

void reconstruct_path(Node *current, int *action_ptr);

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

#endif // PLANNER_H