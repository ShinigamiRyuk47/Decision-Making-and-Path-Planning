/*=================================================================
 *
 * planner.cpp
 *
 *=================================================================*/
#include "/home/aditya/Desktop/Path Planning/16782_HW1_fall24_v1/16782-HW1/code/include/planner.h"
#include <bits/stdc++.h>
#include <math.h>
#include <queue>
#include <vector>
#include <iostream>
#include <unordered_map>

using namespace std;

#define GETMAPINDEX(X, Y, XSIZE, YSIZE) ((Y - 1) * XSIZE + (X - 1))

#if !defined(MAX)
#define MAX(A, B) ((A) > (B) ? (A) : (B))
#endif

#if !defined(MIN)
#define MIN(A, B) ((A) < (B) ? (A) : (B))
#endif

#define NUMOFDIRS 8

int cost(int new_x, int new_y, int curr_x, int curr_y)
{
    if (abs(new_x - curr_x) <= 1 && abs(new_y - curr_y) <= 1)
    {
        return 2;
    }
    else
    {
        return 1;
    }
}

double heuristic_dist(int x1, int y1, int x2, int y2)
{
    // Euclidean distance
    // return sqrt((x1 - x2) * (x1 - x2) + (y1 - y2) * (y1 - y2));

    return sqrt(2) * MIN(abs(x1 - x2), abs(y1 - y2)) + MAX(abs(x1 - x2), abs(y1 - y2)) - MIN(abs(x1 - x2), abs(y1 - y2));
}

double velocity_adjusted_heuristic(int x1, int y1, int x2, int y2, int robot_velocity, int target_velocity, int curr_time, int target_steps, int *target_traj)
{
    // Predict future position of the target
    int future_time = MIN(curr_time + 1, target_steps - 1);
    int target_future_x = target_traj[future_time];
    int target_future_y = target_traj[future_time + target_steps];

    // Euclidean distance to the future position
    double distance = sqrt(2) * MIN(abs(x1 - target_future_x), abs(y1 - target_future_y)) + 
                      MAX(abs(x1 - target_future_x), abs(y1 - target_future_y)) - 
                      MIN(abs(x1 - target_future_x), abs(y1 - target_future_y));

    // Adjust the heuristic based on the relative velocities
    double velocity_ratio = (double)robot_velocity / target_velocity;
    return distance / velocity_ratio; // Penalty for slower robot
}


void reconstruct_path(Node *current, int *action_ptr)
{
    // Traverse the path from the current node back to the start node
    std::vector<Node *> path;
    while (current != nullptr)
    {
        path.push_back(current);
        current = current->parent;
    }

    // The path is in reverse order, so we need to reverse it
    std::reverse(path.begin(), path.end());

    // Set the action pointer to the coordinates of the node after the start node
    if (path.size() > 1)
    {
        action_ptr[0] = path[1]->x;
        action_ptr[1] = path[1]->y;
    }
    else
    {
        // If there is no node after the start node, stay in the current position
        action_ptr[0] = path[0]->x;
        action_ptr[1] = path[0]->y;
    }
}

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
    int *action_ptr)
{
    // 8-connected grid
    int dX[NUMOFDIRS] = {-1, -1, -1, 0, 0, 1, 1, 1};
    int dY[NUMOFDIRS] = {-1, 0, 1, -1, 1, -1, 0, 1};

    // For final goal
    // int look_ahead = 451;
    int goalposeX = target_traj[target_steps - 1];
    int goalposeY = target_traj[target_steps - 1 + target_steps];

    // int goalposeX = target_traj[MIN(target_steps - 1 + look_ahead, 2 * target_steps - 1)];
    // int goalposeY = target_traj[MIN(target_steps - 1 + look_ahead + target_steps, 2 * target_steps - 1)];

    // int goalposeX = targetposeX;
    // int goalposeY = targetposeY;

    // Priority queue for open list
    std::priority_queue<Node *, std::vector<Node *>, CompareNode> open_list;
    // Set for closed list
    std::set<std::pair<int, int>> closed_list;
    std::unordered_map<std::pair<int, int>, Node *, pair_hash> open_map;
    std::unordered_map<std::pair<int, int>, double, pair_hash> g_map;

    // Create start node
    Node *start = new Node(robotposeX, robotposeY, 0, heuristic_dist(robotposeX, robotposeY, goalposeX, goalposeY));
    open_list.push(start);
    open_map[std::make_pair(robotposeX, robotposeY)] = start;
    g_map[std::make_pair(robotposeX, robotposeY)] = 0;

    while (!open_list.empty())
    {
        // Get the node with the smallest f-value
        Node *current = open_list.top();
        open_list.pop();

        if (current->x == goalposeX && current->y == goalposeY)
        {
            std::cout << "Goal reached!" << std::endl;
            reconstruct_path(current, action_ptr);
            return;
        }

        // Check all the neighbors
        for (int i = 0; i < NUMOFDIRS; i++)
        {
            int new_x = current->x + dX[i];
            int new_y = current->y + dY[i];

            // Check if the neighbor is within the map
            if (new_x >= 1 && new_x <= x_size && new_y >= 1 && new_y <= y_size)
            {
                // Check if the neighbor is free
                if (map[GETMAPINDEX(new_x, new_y, x_size, y_size)] >= 0 && map[GETMAPINDEX(new_x, new_y, x_size, y_size)] < collision_thresh && closed_list.find(std::make_pair(new_x, new_y)) == closed_list.end())
                {

                    double g_new = current->g + map[GETMAPINDEX(new_x, new_y, x_size, y_size)];

                    // Check if the neighbor is in the open list
                    if (open_map.find(std::make_pair(new_x, new_y)) != open_map.end())
                    {
                        Node *neighbor = open_map[std::make_pair(new_x, new_y)];
                        if (g_new < neighbor->g)
                        {
                            neighbor->g = g_new;
                            neighbor->f = neighbor->g + neighbor->h;
                            neighbor->parent = current;
                        }
                    }
                    else
                    {
                        // Create a new node for the neighbor
                        // Node *neighbor = new Node(new_x, new_y, g_new, heuristic_dist(new_x, new_y, goalposeX, goalposeY), current);
                        Node *neighbor = new Node(new_x, new_y, g_new, velocity_adjusted_heuristic(new_x, new_y, goalposeX, goalposeY, 1, 1, curr_time, target_steps, target_traj), current);
                        open_list.push(neighbor);
                        open_map[std::make_pair(new_x, new_y)] = neighbor;
                        g_map[std::make_pair(new_x, new_y)] = g_new;
                    }
                }
            }
        }

        // Add the current node to the closed list
        closed_list.insert(std::make_pair(current->x, current->y));
    }

    // If no path found, default to staying in the current position
    action_ptr[0] = robotposeX;
    action_ptr[1] = robotposeY;
    return;
}