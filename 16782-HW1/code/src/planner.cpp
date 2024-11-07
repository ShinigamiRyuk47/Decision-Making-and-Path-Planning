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

std::unordered_map<std::pair<int, int>, double, pair_hash> h_map;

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
    // return 1*sqrt((x1 - x2) * (x1 - x2) + (y1 - y2) * (y1 - y2));

    return 1*sqrt(2) * MIN(abs(x1 - x2), abs(y1 - y2)) + MAX(abs(x1 - x2), abs(y1 - y2)) - MIN(abs(x1 - x2), abs(y1 - y2));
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

void reconstruct_Dij_path(Dij_Node *curr)
{
    std::vector<Dij_Node *> path;
    while (curr != nullptr)
    {
        path.push_back(curr);
        h_map[std::make_pair(curr->x, curr->y)] = 0*curr->g;
        curr = curr->parent;
    }

    std::cout << "Backward Dijkstra path generated" << std::endl;
}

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
                       int *action_ptr)
{
    // 8-connected grid
    int dX[NUMOFDIRS] = {-1, -1, -1, 0, 0, 1, 1, 1};
    int dY[NUMOFDIRS] = {-1, 0, 1, -1, 1, -1, 0, 1};

    // For final goal
    int goalposeX = robotposeX;
    int goalposeY = robotposeY;

    targetposeX = target_traj[target_steps - 1];
    targetposeY = target_traj[target_steps - 1 + target_steps];

    // Priority queue for open list
    std::priority_queue<Dij_Node *, std::vector<Dij_Node *>, CompareDijNode> open_list_dij;
    std::set<std::pair<int, int>> closed_list_dij;
    std::unordered_map<std::pair<int, int>, Dij_Node *, pair_hash> open_map_dij;

    // Create start node
    Dij_Node *start = new Dij_Node(targetposeX, targetposeY, 0);
    open_list_dij.push(start);
    open_map_dij[std::make_pair(targetposeX, targetposeY)] = start;
    h_map[std::make_pair(targetposeX, targetposeY)] = 0;

    while (!open_map_dij.empty())
    {
        Dij_Node *curr = open_list_dij.top();
        open_list_dij.pop();

        if (curr->x == goalposeX && curr->y == goalposeY)
        {
            std::cout << "Robot reached by Dijkstra" << std::endl;
            reconstruct_Dij_path(curr);  // Build the path and store it in h_map
            break;  // Stop the loop since we've reached the goal
        }

        for (int i = 0; i < NUMOFDIRS; i++)
        {
            int new_x = curr->x + dX[i];
            int new_y = curr->y + dY[i];

            if (new_x >= 1 && new_x <= x_size && new_y >= 1 && new_y <= y_size)
            {
                if (map[GETMAPINDEX(new_x, new_y, x_size, y_size)] >= 0 && map[GETMAPINDEX(new_x, new_y, x_size, y_size)] < collision_thresh && closed_list_dij.find(std::make_pair(new_x, new_y)) == closed_list_dij.end())
                {
                    double g_new = curr->g + map[GETMAPINDEX(new_x, new_y, x_size, y_size)];

                    if (open_map_dij.find(std::make_pair(new_x, new_y)) != open_map_dij.end())
                    {
                        Dij_Node *neighbor = open_map_dij[std::make_pair(new_x, new_y)];
                        if (g_new < h_map[std::make_pair(new_x, new_y)])
                        {
                            // h_map[std::make_pair(new_x, new_y)] = g_new;
                            neighbor->g = g_new;
                            neighbor->f = g_new;
                            neighbor->parent = curr;
                        }
                    }
                    else
                    {
                        Dij_Node *neighbor = new Dij_Node(new_x, new_y, g_new, curr);
                        open_list_dij.push(neighbor);
                        open_map_dij[std::make_pair(new_x, new_y)] = neighbor;
                        // h_map[std::make_pair(new_x, new_y)] = g_new;
                    }
                }
            }
        }
        closed_list_dij.insert(std::make_pair(curr->x, curr->y));
        // h_map[std::make_pair(curr->x, curr->y)] = curr->g;
    }

    // Cleanup: Release all dynamically allocated Dij_Node objects
    for (auto &pair : open_map_dij)
    {
        delete pair.second;  // Delete each Dij_Node
    }
    
    // Clear data structures
    open_map_dij.clear();
    closed_list_dij.clear();

    // Return whether the goal was reached or not
    return h_map.find(std::make_pair(goalposeX, goalposeY)) != h_map.end();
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

    // if (curr_time == 0)
    // {
    //     bool reached = backward_dijkstra(map, collision_thresh, x_size, y_size, robotposeX, robotposeY, target_steps, target_traj, targetposeX, targetposeY, curr_time, action_ptr);
    //     if (reached)
    //     {
    //         std::cout << "h map generated recieved by planner" << std::endl;
    //     }
    //     else
    //     {
    //         std::cout << "Robot not reachable by Dijkstra" << std::endl;
    //     }
    // }

    // 8-connected grid
    int dX[NUMOFDIRS] = {-1, -1, -1, 0, 0, 1, 1, 1};
    int dY[NUMOFDIRS] = {-1, 0, 1, -1, 1, -1, 0, 1};

    double w2 = 1;

    //For final goal
    int goalposeX = target_traj[target_steps - 1];
    int goalposeY = target_traj[target_steps - 1 + target_steps];

    // int goalposeX = targetposeX;
    // int goalposeY = targetposeY;

    for (int i = 0; i <= target_steps-curr_time; i++)
    {
        if (sqrt((robotposeX - target_traj[curr_time+i]) * (robotposeX - target_traj[curr_time+i]) + (robotposeY - target_traj[curr_time+i+target_steps]) * (robotposeY - target_traj[curr_time+i+target_steps])) < i)
        {
            goalposeX = target_traj[curr_time+i];
            goalposeY = target_traj[curr_time+i+target_steps];
            if (targetposeX == goalposeX && targetposeY == goalposeY)
            {
                w2 = 100;
            }
            else
            {
                w2 = 1;
            }
            break;
        }
    }

    // Priority queue for open list
    std::priority_queue<Node *, std::vector<Node *>, CompareNode> open_list;
    // Set for closed list
    std::set<std::pair<int, int>> closed_list;
    std::unordered_map<std::pair<int, int>, Node *, pair_hash> open_map;
    std::unordered_map<std::pair<int, int>, double, pair_hash> g_map;

    // Create start node
    // Node *start = new Node(robotposeX, robotposeY, 0, heuristic_dist(robotposeX, robotposeY, goalposeX, goalposeY));
    double h1 = h_map[std::make_pair(robotposeX, robotposeY)];
    double h2 = heuristic_dist(robotposeX, robotposeY, goalposeX, goalposeY);
    Node *start = new Node(robotposeX, robotposeY, 0, h2);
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
                //  && h_map.find(std::make_pair(new_x, new_y)) != h_map.end()
                if (map[GETMAPINDEX(new_x, new_y, x_size, y_size)] >= 0 && map[GETMAPINDEX(new_x, new_y, x_size, y_size)] < collision_thresh && closed_list.find(std::make_pair(new_x, new_y)) == closed_list.end())
                {
                    double g_new = current->g + map[GETMAPINDEX(new_x, new_y, x_size, y_size)];
                    double h1 = h_map[std::make_pair(new_x, new_y)];
                    double h2 = heuristic_dist(new_x, new_y, goalposeX, goalposeY); 

                    // Check if the neighbor is in the open list
                    if (open_map.find(std::make_pair(new_x, new_y)) != open_map.end())
                    {
                        Node *neighbor = open_map[std::make_pair(new_x, new_y)];
                        if (g_new < neighbor->g)
                        {
                            neighbor->g = g_new; 
                            neighbor->f = neighbor->g + neighbor->h;
                            neighbor->parent = current;
                            // Update the g_map for this node
                            g_map[std::make_pair(new_x, new_y)] = g_new;
                        }
                    }
                    else
                    {
                        // Create a new node for the neighbor
                        Node *neighbor = new Node(new_x, new_y, g_new, w2*h2, current);
                        // Node *neighbor = new Node(new_x, new_y, g_new, heuristic_dist(new_x, new_y, goalposeX, goalposeY), current);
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

    // Cleanup: Release all dynamically allocated Dij_Node objects
    for (auto &pair : open_map)
    {
        delete pair.second;  // Delete each Dij_Node
    }
    
    // Clear data structures
    open_map.clear();
    closed_list.clear();

    // If no path found, default to staying in the current position
    action_ptr[0] = robotposeX;
    action_ptr[1] = robotposeY;
    return;
}