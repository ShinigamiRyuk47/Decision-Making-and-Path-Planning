/*=================================================================
 *
 * planner.cpp
 *
 *=================================================================*/
#include <math.h>
#include <random>
#include <vector>
#include <array>
#include <algorithm>

#include <tuple>
#include <string>
#include <stdexcept>
#include <regex> // For regex and split logic
#include <iostream> // cout, endl
#include <fstream> // For reading/writing files
#include <assert.h> 
// #include <flann/flann.hpp>
#include <queue> // For priority queue in A* search
#include <unordered_map> // For storing graph nodes
#include <limits> // For setting infinity distance
#include <memory>


/* Input Arguments */
#define	MAP_IN      prhs[0]
#define	ARMSTART_IN	prhs[1]
#define	ARMGOAL_IN     prhs[2]
#define	PLANNER_ID_IN     prhs[3]

/* Planner Ids */
#define RRT         0
#define RRTCONNECT  1
#define RRTSTAR     2
#define PRM         3

/* Output Arguments */
#define	PLAN_OUT	plhs[0]
#define	PLANLENGTH_OUT	plhs[1]

#define GETMAPINDEX(X, Y, XSIZE, YSIZE) (Y*XSIZE + X)

#if !defined(MAX)
#define	MAX(A, B)	((A) > (B) ? (A) : (B))
#endif

#if !defined(MIN)
#define	MIN(A, B)	((A) < (B) ? (A) : (B))
#endif

#define PI 3.141592654

//the length of each link in the arm
#define LINKLENGTH_CELLS 10

#ifndef MAPS_DIR
#define MAPS_DIR "../maps"
#endif
#ifndef OUTPUT_DIR
#define OUTPUT_DIR "../output"
#endif


// Some potentially helpful imports
using std::vector;
using std::array;
using std::string;
using std::runtime_error;
using std::tuple;
using std::make_tuple;
using std::tie;
using std::cout;
using std::endl;
using std::pair;

//*******************************************************************************************************************//
//                                                                                                                   //
//                                                GIVEN FUNCTIONS                                                    //
//                                                                                                                   //
//*******************************************************************************************************************//

/// @brief 
/// @param filepath 
/// @return map, x_size, y_size
tuple<double*, int, int> loadMap(string filepath) {
	std::FILE *f = fopen(filepath.c_str(), "r");
	if (f) {
	}
	else {
		printf("Opening file failed! \n");
		throw runtime_error("Opening map file failed!");
	}
	int height, width;
	if (fscanf(f, "height %d\nwidth %d\n", &height, &width) != 2) {
		throw runtime_error("Invalid loadMap parsing map metadata");
	}
	
	////// Go through file and add to m_occupancy
	double* map = new double[height*width];

	double cx, cy, cz;
	for (int y = 0; y < height; y++) {
		for (int x = 0; x < width; x++) {
			char c;
			do {
				if (fscanf(f, "%c", &c) != 1) {
					throw runtime_error("Invalid parsing individual map data");
				}
			} while (isspace(c));
			if (!(c == '0')) { 
				map[y+x*width] = 1; // Note transposed from visual
			} else {
				map[y+x*width] = 0;
			}
		}
	}
	fclose(f);
	return make_tuple(map, width, height);
}

// Splits string based on deliminator
vector<string> split(const string& str, const string& delim) {   
		// https://stackoverflow.com/questions/14265581/parse-split-a-string-in-c-using-string-delimiter-standard-c/64886763#64886763
		const std::regex ws_re(delim);
		return { std::sregex_token_iterator(str.begin(), str.end(), ws_re, -1), std::sregex_token_iterator() };
}


double* doubleArrayFromString(string str) {
	vector<string> vals = split(str, ",");
	double* ans = new double[vals.size()];
	for (int i = 0; i < vals.size(); ++i) {
		ans[i] = std::stod(vals[i]);
	}
	return ans;
}

bool equalDoubleArrays(double* v1, double *v2, int size) {
    for (int i = 0; i < size; ++i) {
        if (abs(v1[i]-v2[i]) > 1e-3) {
            cout << endl;
            return false;
        }
    }
    return true;
}

typedef struct {
	int X1, Y1;
	int X2, Y2;
	int Increment;
	int UsingYIndex;
	int DeltaX, DeltaY;
	int DTerm;
	int IncrE, IncrNE;
	int XIndex, YIndex;
	int Flipped;
} bresenham_param_t;

void ContXY2Cell(double x, double y, short unsigned int* pX, short unsigned int *pY, int x_size, int y_size) {
	double cellsize = 1.0;
	//take the nearest cell
	*pX = (int)(x/(double)(cellsize));
	if( x < 0) *pX = 0;
	if( *pX >= x_size) *pX = x_size-1;

	*pY = (int)(y/(double)(cellsize));
	if( y < 0) *pY = 0;
	if( *pY >= y_size) *pY = y_size-1;
}


void get_bresenham_parameters(int p1x, int p1y, int p2x, int p2y, bresenham_param_t *params) {
	params->UsingYIndex = 0;

	if (fabs((double)(p2y-p1y)/(double)(p2x-p1x)) > 1)
		(params->UsingYIndex)++;

	if (params->UsingYIndex)
		{
			params->Y1=p1x;
			params->X1=p1y;
			params->Y2=p2x;
			params->X2=p2y;
		}
	else
		{
			params->X1=p1x;
			params->Y1=p1y;
			params->X2=p2x;
			params->Y2=p2y;
		}

	 if ((p2x - p1x) * (p2y - p1y) < 0)
		{
			params->Flipped = 1;
			params->Y1 = -params->Y1;
			params->Y2 = -params->Y2;
		}
	else
		params->Flipped = 0;

	if (params->X2 > params->X1)
		params->Increment = 1;
	else
		params->Increment = -1;

	params->DeltaX=params->X2-params->X1;
	params->DeltaY=params->Y2-params->Y1;

	params->IncrE=2*params->DeltaY*params->Increment;
	params->IncrNE=2*(params->DeltaY-params->DeltaX)*params->Increment;
	params->DTerm=(2*params->DeltaY-params->DeltaX)*params->Increment;

	params->XIndex = params->X1;
	params->YIndex = params->Y1;
}

void get_current_point(bresenham_param_t *params, int *x, int *y) {
	if (params->UsingYIndex) {
        *y = params->XIndex;
        *x = params->YIndex;
        if (params->Flipped)
            *x = -*x;
    }
	else {
        *x = params->XIndex;
        *y = params->YIndex;
        if (params->Flipped)
            *y = -*y;
    }
}

int get_next_point(bresenham_param_t *params) {
	if (params->XIndex == params->X2) {
        return 0;
    }
	params->XIndex += params->Increment;
	if (params->DTerm < 0 || (params->Increment < 0 && params->DTerm <= 0))
		params->DTerm += params->IncrE;
	else {
        params->DTerm += params->IncrNE;
        params->YIndex += params->Increment;
	}
	return 1;
}



int IsValidLineSegment(double x0, double y0, double x1, double y1, double*	map,
			 int x_size, int y_size) {
	bresenham_param_t params;
	int nX, nY; 
	short unsigned int nX0, nY0, nX1, nY1;

	//printf("checking link <%f %f> to <%f %f>\n", x0,y0,x1,y1);
		
	//make sure the line segment is inside the environment
	if(x0 < 0 || x0 >= x_size ||
		x1 < 0 || x1 >= x_size ||
		y0 < 0 || y0 >= y_size ||
		y1 < 0 || y1 >= y_size)
		return 0;

	ContXY2Cell(x0, y0, &nX0, &nY0, x_size, y_size);
	ContXY2Cell(x1, y1, &nX1, &nY1, x_size, y_size);

	//printf("checking link <%d %d> to <%d %d>\n", nX0,nY0,nX1,nY1);

	//iterate through the points on the segment
	get_bresenham_parameters(nX0, nY0, nX1, nY1, &params);
	do {
		get_current_point(&params, &nX, &nY);
		if(map[GETMAPINDEX(nX,nY,x_size,y_size)] == 1)
			return 0;
	} while (get_next_point(&params));

	return 1;
}

int IsValidArmConfiguration(double* angles, int numofDOFs, double*	map,
			 int x_size, int y_size) {
    double x0,y0,x1,y1;
    int i;
		
	 //iterate through all the links starting with the base
	x1 = ((double)x_size)/2.0;
	y1 = 0;
	for(i = 0; i < numofDOFs; i++){
		//compute the corresponding line segment
		x0 = x1;
		y0 = y1;
		x1 = x0 + LINKLENGTH_CELLS*cos(2*PI-angles[i]);
		y1 = y0 - LINKLENGTH_CELLS*sin(2*PI-angles[i]);

		//check the validity of the corresponding line segment
		if(!IsValidLineSegment(x0,y0,x1,y1,map,x_size,y_size))
			return 0;
	}    
	return 1;
}

//*******************************************Common helper fcns Start*****************************************************//
double gen_rand_num(double lower_bound, double upper_bound) {
	std::random_device rd;
	std::mt19937 gen(rd());
	std::uniform_real_distribution<> dis(lower_bound, upper_bound);
	return dis(gen);
}

double* gen_rand_config(int numofDOFs, double* map, int x_size, int y_size) {
	double* q = new double[numofDOFs];
	do
	{
		for (int i = 0; i < numofDOFs; i++) {
		    q[i] = gen_rand_num(0, 2*PI);
	    }
	} while (!IsValidArmConfiguration(q, numofDOFs, map, x_size, y_size));
	
	return q;
}
//*******************************************Common helper fcns End*******************************************************//

//**********************************************RRT Helper fcns Start****************************************************//
struct TreeNode {
	double* q;
	TreeNode* parent;
	TreeNode* leftchild;
	TreeNode* rightchild;
	TreeNode(double* q, TreeNode* parent= nullptr, TreeNode* leftchild= nullptr, TreeNode* rightchild= nullptr) : q(q), parent(parent),  leftchild(leftchild), rightchild(rightchild){}
};

TreeNode* insert(TreeNode* root, double* q, int depth, int numJoints) {
    // If the tree is empty, create a new root node
    if (root == nullptr) {
        double* q_copy = new double[numJoints];
        for (int i = 0; i < numJoints; i++) {
            q_copy[i] = q[i];
        }
        TreeNode* newNode = new TreeNode(q_copy);
        cout << "Root node inserted" << endl;
        return newNode;
    }

    // Determine the current axis (based on the depth, alternating between joint angles)
    int axis = depth % numJoints;

    // Compare the new configuration based on the current axis (joint angle)
    if (q[axis] < root->q[axis]) {
        // If smaller, insert into the left subtree
        if (root->leftchild == nullptr) {
            double* q_copy = new double[numJoints];
            for (int i = 0; i < numJoints; i++) {
                q_copy[i] = q[i];
            }
            root->leftchild = new TreeNode(q_copy, root);
            cout << "Left node inserted" << endl;
            return root->leftchild;
        } else {
            return insert(root->leftchild, q, depth + 1, numJoints);
        }
    } else {
        // If larger or equal, insert into the right subtree
        if (root->rightchild == nullptr) {
            double* q_copy = new double[numJoints];
            for (int i = 0; i < numJoints; i++) {
                q_copy[i] = q[i];
            }
            root->rightchild = new TreeNode(q_copy, root);
            cout << "Right node inserted" << endl;
            return root->rightchild;
        } else {
            return insert(root->rightchild, q, depth + 1, numJoints);
        }
    }
}

// TreeNode* insert(TreeNode* root, double* q, int depth, int numJoints) {
//     if (root == nullptr) {
//         double* q_copy = new double[numJoints];
//         for (int i = 0; i < numJoints; i++) {
//             q_copy[i] = q[i];
//         }
//         return new TreeNode(q_copy);
//     }

//     int axis = depth % numJoints;

//     if (q[axis] < root->q[axis]) {
//         root->leftchild = insert(root->leftchild, q, depth + 1, numJoints);
//         if (root->leftchild->parent == nullptr) {
//             root->leftchild->parent = root;
//         }
//     } else {
//         root->rightchild = insert(root->rightchild, q, depth + 1, numJoints);
//         if (root->rightchild->parent == nullptr) {
//             root->rightchild->parent = root;
//         }
//     }

//     cout << "Node inserted" << endl;
//     return root;
// }


double configDistance(double* q1, double* q2, int numJoints) {
	double dist = 0;
	for (int i = 0; i < numJoints; i++) {
		dist += pow(q1[i] - q2[i], 2);
	}
	return sqrt(dist);
}

// Recursive function to find nearest neighbor in a KD-tree
TreeNode* nearestNeighbor(TreeNode* root, double* q, int numJoints, int level, TreeNode* bestNode = nullptr, double bestDist = INFINITY) {
    if (root == nullptr) {
        return bestNode;
    }

    // Calculate the distance to the current node
    double currentDist = configDistance(q, root->q, numJoints);

    // Update best node and best distance if current node is closer
    if (currentDist < bestDist) {
        bestDist = currentDist;
        bestNode = root;
    }

    // Determine the current dimension to compare (cycling through dimensions)
    int cutDim = level % numJoints;

    // Recursively search the closer subtree
    TreeNode* nextBranch = nullptr;
    TreeNode* oppositeBranch = nullptr;

    if (q[cutDim] < root->q[cutDim]) {
        nextBranch = root->leftchild;
        oppositeBranch = root->rightchild;
    } else {
        nextBranch = root->rightchild;
        oppositeBranch = root->leftchild;
    }

    // Recurse on the side of the tree that is closer to the point
    bestNode = nearestNeighbor(nextBranch, q, numJoints, level + 1, bestNode, bestDist);

    // If the current best distance crosses the splitting plane, explore the other side
    if (fabs(q[cutDim] - root->q[cutDim]) < bestDist) {
        bestNode = nearestNeighbor(oppositeBranch, q, numJoints, level + 1, bestNode, bestDist);
    }

    return bestNode;
}


TreeNode* extend(TreeNode* root, double* q_rand, int numJoints, double* map, int x_size, int y_size, double epsilon) {
	// Find the nearest node in the tree to the random configuration
	TreeNode* nearest = nearestNeighbor(root, q_rand, numJoints, 0);
	if (!nearest) {
        cout << "Failed to find nearest neighbor" << endl;
        return nullptr;
    } else {
		cout << "Nearest node found" << endl;
	}

	// Interpolate between the nearest node and the random configuration
	double* q_new = new double[numJoints];
	for (int i = 0; i < numJoints; i++) {
		q_new[i] = nearest->q[i] + epsilon * (q_rand[i] - nearest->q[i]);
	}

	// Check if the new configuration is valid
	if (IsValidArmConfiguration(q_new, numJoints, map, x_size, y_size)) {
		// Insert the new configuration into the tree
		TreeNode* new_node = insert(root, q_new, 0, numJoints);
        cout << "New node extended" << endl;
        delete[] q_new; 
        return new_node;
        // new_node->parent = nearest;

		// /// Check if the new configuration is close enough to the random configuration
        // if (configDistance(q_new, q_rand, numJoints) < 5) {
		// 	cout << "New node extended" << endl;
		// 	delete[] q_new;  // Clean up memory if the extension is not successful
        //     return new_node;  // Return the new node if it's close to the random point
        // }
    }

	delete[] q_new;  // Clean up memory if the extension is not successful
    return nullptr;  // Return nullptr if the extension failed or no goal was reached
}

// Function to backtrack from the goal node to the start node and return the path
vector<TreeNode*> backtrackPath(TreeNode* goal_node) {
    vector<TreeNode*> path;
    
    // Start at the goal node and backtrack to the root using the parent pointers
    TreeNode* current = goal_node;
    while (current != nullptr) {
        path.push_back(current);  // Add the current node to the path
        current = current->parent;  // Move to the parent node
    }

    // The path is currently from goal to start, so we reverse it to go from start to goal
    std::reverse(path.begin(), path.end());

    return path;  // Return the path from start to goal
}

void deleteTree(TreeNode* node) {
    if (node == nullptr) {
        return;
    }

    // Recursively delete left and right subtrees
    deleteTree(node->leftchild);
    deleteTree(node->rightchild);

    // Delete the current node's data and the node itself
    delete[] node->q;
    delete node;
}
//*****************************************RRT Helper fcns End*******************************************************//

//******************************************PRM Helper fcns Start****************************************************//
// Structure for storing graph nodes
struct GraphNode {
    double* q;   // Configuration (joint angles)
    vector<GraphNode*> neighbors; // Neighboring nodes in the graph
    GraphNode(double* q) : q(q) {}
};

// Function to connect nearby nodes in the roadmap
void connectGraphNodes(GraphNode* node, vector<GraphNode*>& roadmap, int numJoints, double* map, int x_size, int y_size, double connection_radius) {
	// Iterate through all nodes in the roadmap
	for (GraphNode* neighbor : roadmap) {
		// Skip the same node
		if (node == neighbor) {
			continue;
		}

		// Check if the distance between the nodes is less than the connection radius
		if (configDistance(node->q, neighbor->q, numJoints) < connection_radius) {
			// Check if the line segment between the nodes is collision-free
			if (IsValidLineSegment(node->q[0], node->q[1], neighbor->q[0], neighbor->q[1], map, x_size, y_size)) {
				// Add the neighbor to the current node's neighbors
				node->neighbors.push_back(neighbor);
				// cout << "Nodes connected" << endl;
			}
		}
	}
}

vector<GraphNode*> graphSearch(GraphNode* startNode, GraphNode* goalNode, int numofDOFs, const vector<GraphNode*>& roadmap) {
    std::unordered_map<GraphNode*, double> dist;
    std::unordered_map<GraphNode*, GraphNode*> prev;
    std::priority_queue<pair<double, GraphNode*>, vector<pair<double, GraphNode*>>, std::greater<>> pq;

    for (auto& node : roadmap) {
        dist[node] = std::numeric_limits<double>::infinity();
		prev[node] = nullptr;  // Initialize previous nodes to null
    }
    dist[startNode] = 0;
    pq.push({0, startNode});

    while (!pq.empty()) {
        GraphNode* current = pq.top().second;
        pq.pop();

		// Debug: Output current node
        cout << "Exploring node with config: ";
        for (int i = 0; i < numofDOFs; i++) {
            cout << current->q[i] << " ";
        }
        cout << endl;

        if (current == goalNode) {
            // Goal reached, backtrack to construct the path
            vector<GraphNode*> path;
            for (GraphNode* node = goalNode; node != nullptr; node = prev[node]) {
				if (node == nullptr) {
					cout << "Error: node is null during path construction." << endl;
					break;
				}
                path.push_back(node);
            }
            std::reverse(path.begin(), path.end());
            return path;
        }

        // Explore neighbors
        for (GraphNode* neighbor : current->neighbors) {
            double alt = dist[current] + configDistance(current->q, neighbor->q, numofDOFs);
            if (alt < dist[neighbor]) {
                dist[neighbor] = alt;
                prev[neighbor] = current;
                pq.push({alt, neighbor});

				// Debug: Output updated neighbor
                cout << "Updating neighbor: ";
                for (int i = 0; i < numofDOFs; i++) {
                    cout << neighbor->q[i] << " ";
                }
                cout << " with dist: " << alt << endl;
            }
        }
    }
    return {}; // Return empty path if no path found
}

//******************************************PRM Helper fcns End******************************************************//


//*******************************************************************************************************************//
//                                                                                                                   //
//                                          DEFAULT PLANNER FUNCTION                                                 //
//                                                                                                                   //
//*******************************************************************************************************************//

void planner(
    double* map,
	int x_size,
	int y_size,
	double* armstart_anglesV_rad,
	double* armgoal_anglesV_rad,
    int numofDOFs,
    double*** plan,
    int* planlength)
{
	//no plan by default
	*plan = NULL;
	*planlength = 0;
		
    //for now just do straight interpolation between start and goal checking for the validity of samples

    double distance = 0;
    int i,j;
    for (j = 0; j < numofDOFs; j++){
        if(distance < fabs(armstart_anglesV_rad[j] - armgoal_anglesV_rad[j]))
            distance = fabs(armstart_anglesV_rad[j] - armgoal_anglesV_rad[j]);
    }
    int numofsamples = (int)(distance/(PI/20));
    if(numofsamples < 2){
        printf("the arm is already at the goal\n");
        return;
    }
    *plan = (double**) malloc(numofsamples*sizeof(double*));
    int firstinvalidconf = 1;
    for (i = 0; i < numofsamples; i++){
		cout << "Sample " << i << endl;
        (*plan)[i] = (double*) malloc(numofDOFs*sizeof(double)); 
        for(j = 0; j < numofDOFs; j++){
            (*plan)[i][j] = armstart_anglesV_rad[j] + ((double)(i)/(numofsamples-1))*(armgoal_anglesV_rad[j] - armstart_anglesV_rad[j]);
        }
        if(!IsValidArmConfiguration((*plan)[i], numofDOFs, map, x_size, y_size) && firstinvalidconf) {
            firstinvalidconf = 1;
            printf("ERROR: Invalid arm configuration!!!\n");
        }
    }    
    *planlength = numofsamples;
    
    return;
}

//*******************************************************************************************************************//
//                                                                                                                   //
//                                              RRT IMPLEMENTATION                                                   //
//                                                                                                                   //
//*******************************************************************************************************************//

static void plannerRRT(
    double *map,
    int x_size,
    int y_size,
    double *armstart_anglesV_rad,
    double *armgoal_anglesV_rad,
    int numofDOFs,
    double ***plan,
    int *planlength)
{
    /* TODO: Replace with your implementation */
    // planner(map, x_size, y_size, armstart_anglesV_rad, armgoal_anglesV_rad, numofDOFs, plan, planlength);

	//no plan by default
	*plan = NULL;
	*planlength = 0;

	int numofsamples = (int)5*1e4;
	double goal_bias = 0.1;  // Probability of sampling the goal
    double epsilon = 3;  // Reduced step size for finer movements
	double goal_threshold = 0.1;
	cout << "Number of samples: " << numofsamples << endl;
    if(numofsamples < 2){
        printf("the arm is already at the goal\n");
        return;
    }

	cout << "Initializing RRT..." << endl;

	TreeNode* root = insert(nullptr, armstart_anglesV_rad, 0, numofDOFs);
	if (!root) {
        cout << "Failed to create root node" << endl;
        return;
    }
	TreeNode* goal_node = nullptr;

	for (int i=0; i <= numofsamples; i++){
		cout << "Sample " << i << endl;
		double* q_rand;
		if (((double)rand() / RAND_MAX) < goal_bias) {
            q_rand = armgoal_anglesV_rad;  // Use the goal configuration
        } else {
            q_rand = gen_rand_config(numofDOFs, map, x_size, y_size);
			if (!q_rand) {
                cout << "Failed to generate random configuration" << endl;
                continue;
            }
        }

		// Try to extend the tree toward the random sample
        TreeNode* new_node = extend(root, q_rand, numofDOFs, map, x_size, y_size, epsilon);
        
        // Check if the goal has been reached (new_node is close to the goal)
        if (configDistance(new_node->q, armgoal_anglesV_rad, numofDOFs) < goal_threshold){
            goal_node = new_node;
            cout << "Goal reached at iteration " << i << endl;
            break;
        }

		if (q_rand != armgoal_anglesV_rad) {
            delete[] q_rand;
        }
		
	}

	if (goal_node) {
        cout << "Extracting path..." << endl;
        vector<TreeNode*> path = backtrackPath(goal_node);
        *planlength = path.size();

        if (*planlength > 0) {
            *plan = (double**)malloc(*planlength * sizeof(double*));
            if (!*plan) {
                cout << "Failed to allocate memory for plan" << endl;
                deleteTree(root);
                return;
            }

            for (int i = 0; i < *planlength; i++) {
                (*plan)[i] = new double[numofDOFs];
                if (!(*plan)[i]) {
                    cout << "Failed to allocate memory for plan[" << i << "]" << endl;
                    // Clean up previously allocated memory
                    for (int j = 0; j < i; j++) {
                        delete[] (*plan)[j];
                    }
                    free(*plan);
                    *plan = NULL;
                    *planlength = 0;
                    deleteTree(root);
                    return;
                }
                for (int j = 0; j < numofDOFs; j++) {
                    (*plan)[i][j] = path[i]->q[j];
                }
            }
            cout << "Path found via RRT" << endl;
            cout << "Path length: " << *planlength << endl;
        } else {
            cout << "No valid path found via RRT" << endl;
        }
    } else {
        cout << "Failed to find a path to the goal via RRT." << endl;
    }

    cout << "Cleaning up RRT tree..." << endl;
    deleteTree(root);
    cout << "RRT planning completed" << endl;
}

//*******************************************************************************************************************//
//                                                                                                                   //
//                                         RRT CONNECT IMPLEMENTATION                                                //
//                                                                                                                   //
//*******************************************************************************************************************//

static void plannerRRTConnect(
    double *map,
    int x_size,
    int y_size,
    double *armstart_anglesV_rad,
    double *armgoal_anglesV_rad,
    int numofDOFs,
    double ***plan,
    int *planlength)
{
    /* TODO: Replace with your implementation */
    planner(map, x_size, y_size, armstart_anglesV_rad, armgoal_anglesV_rad, numofDOFs, plan, planlength);
}

//*******************************************************************************************************************//
//                                                                                                                   //
//                                           RRT STAR IMPLEMENTATION                                                 //
//                                                                                                                   //
//*******************************************************************************************************************//

static void plannerRRTStar(
    double *map,
    int x_size,
    int y_size,
    double *armstart_anglesV_rad,
    double *armgoal_anglesV_rad,
    int numofDOFs,
    double ***plan,
    int *planlength)
{
    /* TODO: Replace with your implementation */
    planner(map, x_size, y_size, armstart_anglesV_rad, armgoal_anglesV_rad, numofDOFs, plan, planlength);
}

//*******************************************************************************************************************//
//                                                                                                                   //
//                                              PRM IMPLEMENTATION                                                   //
//                                                                                                                   //
//*******************************************************************************************************************//

static void plannerPRM(
    double *map,
    int x_size,
    int y_size,
    double *armstart_anglesV_rad,
    double *armgoal_anglesV_rad,
    int numofDOFs,
    double ***plan,
    int *planlength)
{
    /* TODO: Replace with your implementation */
    // planner(map, x_size, y_size, armstart_anglesV_rad, armgoal_anglesV_rad, numofDOFs, plan, planlength);
	//no plan by default
	*plan = NULL;
	*planlength = 0;
		

    double dist = 0;
    for (int j = 0; j < numofDOFs; j++){
        if(dist < fabs(armstart_anglesV_rad[j] - armgoal_anglesV_rad[j]))
            dist = fabs(armstart_anglesV_rad[j] - armgoal_anglesV_rad[j]);
    }
    int numofsamples = (int)(dist/(PI/5000));
	// cout << "Number of samples: " << numofsamples << endl;
    if(numofsamples < 2){
        printf("the arm is already at the goal\n");
        return;
	}

	double connection_radius = 3.0; // Maximum connection distance

	// Step 1: Build Roadmap (Sample valid configurations and connect them)
    vector<GraphNode*> roadmap;

	// Add the start and goal as nodes in the roadmap
    GraphNode* startNode = new GraphNode(armstart_anglesV_rad);
    GraphNode* goalNode = new GraphNode(armgoal_anglesV_rad);
    roadmap.push_back(startNode);
    roadmap.push_back(goalNode);

	// Add random samples to the roadmap which are collision-free
	for (int i = 0; i < numofsamples; i++) {
		// cout << "Sample " << i << endl;
		double* q_rand = gen_rand_config(numofDOFs, map, x_size, y_size);
		roadmap.push_back(new GraphNode(q_rand));
		delete[] q_rand;
	}
	cout << "Samples generated" << endl;

	// Step 2: Connect nearby nodes in the roadmap
	for (GraphNode*& node : roadmap) {
    	connectGraphNodes(node, roadmap, numofDOFs, map, x_size, y_size, connection_radius);
	}
	cout << "Roadmap generated" << endl;

	// Step 3: Perform graph search to find a path from start to goal
    vector<GraphNode*> path = graphSearch(startNode, goalNode, numofDOFs, roadmap);

    // Step 4: Store the result
    if (!path.empty()) {
		cout << "Path found via PRM" << endl;
		cout << "Number of sampled needed:" << numofsamples << endl;
		cout << "Path length: " << path.size() << endl;
        *planlength = path.size();
        *plan = (double**)malloc(*planlength * sizeof(double*));
        for (int i = 0; i < *planlength; i++) {
            (*plan)[i] = path[i]->q;
        }
    } else {
        *plan = nullptr;
        *planlength = 0;
        printf("Failed to find a path using PRM\n");
    }
}

//*******************************************************************************************************************//
//                                                                                                                   //
//                                                MAIN FUNCTION                                                      //
//                                                                                                                   //
//*******************************************************************************************************************//

/** Your final solution will be graded by an grading script which will
 * send the default 6 arguments:
 *    map, numOfDOFs, commaSeparatedStartPos, commaSeparatedGoalPos, 
 *    whichPlanner, outputFilePath
 * An example run after compiling and getting the planner.out executable
 * >> ./planner map1.txt 5 1.57,0.78,1.57,0.78,1.57 0.392,2.35,3.14,2.82,4.71 0 output.txt
 * See the hw handout for full information.
 * If you modify this for testing (e.g. to try out different hyper-parameters),
 * make sure it can run with the original 6 commands.
 * Programs that do not will automatically get a 0.
 * */
int main(int argc, char** argv) {
	double* map;
	int x_size, y_size;

    std::string mapDirPath = MAPS_DIR;
    std::string mapFilePath = mapDirPath + "/" + argv[1];
    std::cout << "Reading problem definition from: " << mapFilePath << std::endl;
	tie(map, x_size, y_size) = loadMap(mapFilePath);
	const int numOfDOFs = std::stoi(argv[2]);
	double* startPos = doubleArrayFromString(argv[3]);
	double* goalPos = doubleArrayFromString(argv[4]);
	int whichPlanner = std::stoi(argv[5]);

    std::string outputDir = OUTPUT_DIR;
	string outputFile = outputDir + "/" + argv[6];
	std::cout << "Writing solution to: " << outputFile << std::endl;

	if(!IsValidArmConfiguration(startPos, numOfDOFs, map, x_size, y_size)||
			!IsValidArmConfiguration(goalPos, numOfDOFs, map, x_size, y_size)) {
		throw runtime_error("Invalid start or goal configuration!\n");
	}

	///////////////////////////////////////
	//// Feel free to modify anything below. Be careful modifying anything above.

	double** plan = NULL;
	int planlength = 0;

    // Call the corresponding planner function
    if (whichPlanner == PRM)
    {
        plannerPRM(map, x_size, y_size, startPos, goalPos, numOfDOFs, &plan, &planlength);
    }
    else if (whichPlanner == RRT)
    {
        plannerRRT(map, x_size, y_size, startPos, goalPos, numOfDOFs, &plan, &planlength);
    }
    else if (whichPlanner == RRTCONNECT)
    {
        plannerRRTConnect(map, x_size, y_size, startPos, goalPos, numOfDOFs, &plan, &planlength);
    }
    else if (whichPlanner == RRTSTAR)
    {
        plannerRRTStar(map, x_size, y_size, startPos, goalPos, numOfDOFs, &plan, &planlength);
    }
    else
    {
        planner(map, x_size, y_size, startPos, goalPos, numOfDOFs, &plan, &planlength);
    }

	//// Feel free to modify anything above.
	//// If you modify something below, please change it back afterwards as my 
	//// grading script will not work and you will recieve a 0.
	///////////////////////////////////////

    // Your solution's path should start with startPos and end with goalPos
    if (!equalDoubleArrays(plan[0], startPos, numOfDOFs) || 
    	!equalDoubleArrays(plan[planlength-1], goalPos, numOfDOFs)) {
		throw std::runtime_error("Start or goal position not matching");
	}

	/** Saves the solution to output file
	 * Do not modify the output log file output format as it is required for visualization
	 * and for grading.
	 */
	std::ofstream m_log_fstream;
	m_log_fstream.open(outputFile, std::ios::trunc); // Creates new or replaces existing file
	if (!m_log_fstream.is_open()) {
		throw std::runtime_error("Cannot open file");
	}
	m_log_fstream << mapFilePath << endl; // Write out map name first
	/// Then write out all the joint angles in the plan sequentially
	for (int i = 0; i < planlength; ++i) {
		for (int k = 0; k < numOfDOFs; ++k) {
			m_log_fstream << plan[i][k] << ",";
		}
		m_log_fstream << endl;
	}
}
