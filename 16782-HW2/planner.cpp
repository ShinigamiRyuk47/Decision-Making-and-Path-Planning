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

#include <stdlib.h>
#include <math.h>
#include <stdio.h>
#include <stdbool.h>
#include <queue> // For priority queue in A* search
#include <unordered_map> // For storing graph nodes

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
using std::copy;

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

// Node structure for RRT
typedef struct RRTNode {
    double* config;           // Configuration of the arm
    struct RRTNode* parent;   // Pointer to the parent node
	double cost;
} RRTNode;

// Function to calculate the Euclidean distance between two configurations
double calculateDistance(double* config1, double* config2, int numofDOFs) {
    double distance = 0.0;
    for (int i = 0; i < numofDOFs; i++) {
        distance += pow(config1[i] - config2[i], 2);
    }
    return sqrt(distance);
}

// Function to calculate the cost based on joint angle differences with wraparound
double calculateCost(double* config1, double* config2, int numofDOFs) {
    double cost = 0.0;
    for (int i = 0; i < numofDOFs; i++) {
        double difsPos = fabs(config1[i] - config2[i]);
        cost += fmin(difsPos, fabs(2 * PI - difsPos));  // Minimum of direct and wraparound difference
    }
    return cost;
}

// Function to generate random configuration
void generateRandomConfig(double* randConfig, int numofDOFs) {
    for (int i = 0; i < numofDOFs; i++) {
        randConfig[i] = ((double) rand() / RAND_MAX) * 2 * PI;  // Assuming joint limits are [0, 2*PI]
    }
}

// Function to find the nearest node in the tree
RRTNode* findNearestNode(RRTNode** tree, int treeSize, double* randConfig, int numofDOFs) {
    RRTNode* nearest = tree[0];
    double minCost = calculateCost(tree[0]->config, randConfig, numofDOFs);
    for (int i = 1; i < treeSize; i++) {
        double cost = calculateCost(tree[i]->config, randConfig, numofDOFs);
        if (cost < minCost) {
            minCost = cost;
            nearest = tree[i];
        }
    }
    return nearest;
}

// Function to steer the tree towards the random configuration
void steer(double* nearestConfig, double* randConfig, double* newConfig, int numofDOFs, double stepSize) {
    double distance = calculateDistance(nearestConfig, randConfig, numofDOFs); //not using Eulicdian Distance here
	double totalCost = calculateCost(nearestConfig, randConfig, numofDOFs);
    if (totalCost < stepSize) {
        for (int i = 0; i < numofDOFs; i++) {
            newConfig[i] = randConfig[i];
        }
    } else {
        for (int i = 0; i < numofDOFs; i++) {
            newConfig[i] = nearestConfig[i] + (randConfig[i] - nearestConfig[i]) * stepSize / distance;
        }
    }
}

static void plannerRRT(
    double *map,
    int x_size,
    int y_size,
    double *armstart_anglesV_rad,
    double *armgoal_anglesV_rad,
    int numofDOFs,
    double ***plan,
    int *planlength)
	/* TODO: Replace with your implementation */
{
    // Initialize RRT
    int maxIterations = 100000;
    double stepSize = PI / 15;  // Step size for moving towards random configurations
    double goalBias = 0.1;      // Probability of directly sampling the goal

    RRTNode** tree = (RRTNode**) malloc(maxIterations * sizeof(RRTNode*));
    tree[0] = (RRTNode*) malloc(sizeof(RRTNode));
    tree[0]->config = (double*) malloc(numofDOFs * sizeof(double));
    for (int i = 0; i < numofDOFs; i++) {
        tree[0]->config[i] = armstart_anglesV_rad[i];
    }
    tree[0]->parent = NULL;

    int treeSize = 1;
    bool goalReached = false;

    for (int iter = 0; iter < maxIterations; iter++) {
        // Step 1: Sample random configuration
        double* randConfig = (double*) malloc(numofDOFs * sizeof(double));
        if ((double) rand() / RAND_MAX < goalBias) {
            // With goalBias probability, sample the goal directly
            for (int i = 0; i < numofDOFs; i++) {
                randConfig[i] = armgoal_anglesV_rad[i];
            }
        } else {
            generateRandomConfig(randConfig, numofDOFs);
        }

        // Step 2: Find nearest node in the tree
        RRTNode* nearestNode = findNearestNode(tree, treeSize, randConfig, numofDOFs);

        // Step 3: Steer towards the random configuration
        double* newConfig = (double*) malloc(numofDOFs * sizeof(double));
        steer(nearestNode->config, randConfig, newConfig, numofDOFs, stepSize);

        // Step 4: Check validity of the new configuration
        if (!IsValidArmConfiguration(newConfig, numofDOFs, map, x_size, y_size)) {
            free(randConfig);
            free(newConfig);
            continue;
        }

        // Step 5: Add the new configuration to the tree
        tree[treeSize] = (RRTNode*) malloc(sizeof(RRTNode));
        tree[treeSize]->config = newConfig;
        tree[treeSize]->parent = nearestNode;
        treeSize++;

        // Step 6: Check if we have reached the goal
        if (calculateCost(newConfig, armgoal_anglesV_rad, numofDOFs) < 1e-3) { 
            goalReached = true;
            break;
        }

        free(randConfig);
    }

    // Step 7: If goal reached, construct the path
    if (goalReached) {
        *planlength = 0;
        RRTNode* currentNode = tree[treeSize - 1];
        while (currentNode != NULL) {
            (*planlength)++;
            currentNode = currentNode->parent;
        }

        *plan = (double**) malloc((*planlength) * sizeof(double*));
        currentNode = tree[treeSize - 1];
        for (int i = *planlength - 1; i >= 0; i--) {
            (*plan)[i] = (double*) malloc(numofDOFs * sizeof(double));
            for (int j = 0; j < numofDOFs; j++) {
                (*plan)[i][j] = currentNode->config[j];
            }
            currentNode = currentNode->parent;
        }

        cout << "RRT found a path to the goal with path length " << *planlength << endl;
        cout << "Number of nodes in tree: " << treeSize << "\n" << endl;
    } else {
        cout << "Failed to find path via RRT" << endl;
    }

    return;
}

//*******************************************************************************************************************//
//                                                                                                                   //
//                                         RRT CONNECT IMPLEMENTATION                                                //
//                                                                                                                   //
//*******************************************************************************************************************//

// Attempt to connect TreeA to TreeB, return true if connected
bool connectTrees(RRTNode** treeA, int* treeASize, RRTNode** treeB, int* treeBSize, double* goalConfig, int numofDOFs, double* map, int x_size, int y_size, double stepSize) {
    // Find the nearest node in TreeA to the goalConfig
    RRTNode* nearestNode = findNearestNode(treeA, *treeASize, goalConfig, numofDOFs);

    // Create a new configuration by steering from nearestNode to goalConfig
    double* newConfig = (double*) malloc(numofDOFs * sizeof(double));
    steer(nearestNode->config, goalConfig, newConfig, numofDOFs, stepSize);
    
    // Check if the new configuration is valid
    if (IsValidArmConfiguration(newConfig, numofDOFs, map, x_size, y_size)) {
        // Add the new configuration to TreeA
        treeA[*treeASize] = (RRTNode*) malloc(sizeof(RRTNode));
        treeA[*treeASize]->config = newConfig;
        treeA[*treeASize]->parent = nearestNode;
        (*treeASize)++;

        // Now, check if the new configuration in TreeA is close to any node in TreeB
        RRTNode* nearestInTreeB = findNearestNode(treeB, *treeBSize, newConfig, numofDOFs);
        double cost = calculateCost(newConfig, nearestInTreeB->config, numofDOFs);

        if (cost < stepSize) { // Use step size as a threshold to check if the trees are connected
            return true;  // Trees are connected
        }
    } else {
        // Free the configuration if it was invalid
        free(newConfig);
    }

    return false;  // Trees are not connected
}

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

    int maxIterations = 10000;
    double stepSize = PI / 15;  // Step size for steering
	double goalBias = 0.1; //goal biasing
    // Initialize two trees: TreeA (start tree), TreeB (goal tree)
    RRTNode** TreeA = (RRTNode**) malloc(maxIterations * sizeof(RRTNode*));
    RRTNode** TreeB = (RRTNode**) malloc(maxIterations * sizeof(RRTNode*));

    TreeA[0] = (RRTNode*) malloc(sizeof(RRTNode));
    TreeA[0]->config = (double*) malloc(numofDOFs * sizeof(double));
    for (int i = 0; i < numofDOFs; i++) {
        TreeA[0]->config[i] = armstart_anglesV_rad[i];
    }
    TreeA[0]->parent = NULL;
    int treeASize = 1;

    TreeB[0] = (RRTNode*) malloc(sizeof(RRTNode));
    TreeB[0]->config = (double*) malloc(numofDOFs * sizeof(double));
    for (int i = 0; i < numofDOFs; i++) {
        TreeB[0]->config[i] = armgoal_anglesV_rad[i];
    }
    TreeB[0]->parent = NULL;
    int treeBSize = 1;

    bool connected = false;
    for (int iter = 0; iter < maxIterations; iter++) {
        // Sample a random configuration
        double* randConfig = (double*) malloc(numofDOFs * sizeof(double));
        // generateRandomConfig(randConfig, numofDOFs);
		if ((double)rand() / RAND_MAX < goalBias) {
            // Bias towards the goal configuration
            for (int i = 0; i < numofDOFs; i++) {
                randConfig[i] = armgoal_anglesV_rad[i];
            }
        } else {
            // Generate a random configuration
            generateRandomConfig(randConfig, numofDOFs);
        }
        // Step 1: Grow TreeA towards the random configuration
        if (connectTrees(TreeA, &treeASize, TreeB, &treeBSize, randConfig, numofDOFs, map, x_size, y_size, stepSize)) {
            connected = true;
            //free(randConfig);
            break;
        }

        // Step 2: Grow TreeB towards the newly extended node in TreeA
        if (connectTrees(TreeB, &treeBSize, TreeA, &treeASize, randConfig, numofDOFs, map, x_size, y_size, stepSize)) {
            connected = true;
            //free(randConfig);
            break;
        }

        free(randConfig);

		// Swap the trees (TreeA becomes TreeB and vice versa)
		// RRTNode** tempTree = TreeA;
		// TreeA = TreeB;
		// TreeB = tempTree;

		// int tempSize = treeASize;
		// treeASize = treeBSize;
		// treeBSize = tempSize;
    }

    if (connected) {
		// Path has been found, reconstruct the plan
		*planlength = 0;

		// Get the newly added node in TreeA that connects to TreeB
		RRTNode* connectingNodeA = TreeA[treeASize - 1];

		// Find the nearest node in TreeB to connectingNodeA
		RRTNode* nearestInTreeB = findNearestNode(TreeB, treeBSize, connectingNodeA->config, numofDOFs);

		// Step 1: Count the number of nodes in TreeA (from start to connectingNodeA)
		RRTNode* currentNode = connectingNodeA; // Start from the connecting node in TreeA
		while (currentNode != NULL) {
			(*planlength)++;
			currentNode = currentNode->parent;
		}

		// Step 2: Count the number of nodes in TreeB (from nearestInTreeB to the goal)
		currentNode = nearestInTreeB; // Start from the nearest node in TreeB
		while (currentNode != NULL) {
			(*planlength)++;
			currentNode = currentNode->parent;
		}

		// Allocate memory for the plan
		*plan = (double**) malloc((*planlength) * sizeof(double*));
		int idx = 0;

		// Step 3: Trace TreeA from the start to connectingNodeA (forward order)
		currentNode = connectingNodeA; // Start from the connecting node in TreeA
		RRTNode* tempStack[treeASize]; // Stack to reverse TreeA trace

		int tempIdx = 0;
		while (currentNode != NULL) {
			tempStack[tempIdx++] = currentNode; // Push nodes onto the stack
			currentNode = currentNode->parent;
		}

		// Pop from the stack to get TreeA in correct order (from start to connection)
		for (int i = tempIdx - 1; i >= 0; i--) {
			(*plan)[idx] = (double*) malloc(numofDOFs * sizeof(double));
			for (int j = 0; j < numofDOFs; j++) {
				(*plan)[idx][j] = tempStack[i]->config[j];
			}
			idx++;
		}

		// Step 4: Trace TreeB from nearestInTreeB to the goal and reverse it
		currentNode = nearestInTreeB; // Start from nearest node in TreeB
		RRTNode* tempStackB[treeBSize]; // Stack to reverse TreeB trace

		int tempIdxB = 0;
		while (currentNode != NULL) {
			tempStackB[tempIdxB++] = currentNode; // Push nodes from TreeB onto the stack
			currentNode = currentNode->parent;
		}

		// Pop from the stack to get TreeB in the correct order (from connection to goal)
		for (int i = 0; i < tempIdxB; i++) { // Pop in reverse order
			(*plan)[idx] = (double*) malloc(numofDOFs * sizeof(double));
			for (int j = 0; j < numofDOFs; j++) {
				(*plan)[idx][j] = tempStackB[i]->config[j];
			}
			idx++;
		}
        cout << "RRT-Connect found a path to the goal with path length " << *planlength << endl;
        cout << "Number of nodes in Tree: " << treeASize+treeBSize << "\n" << endl;
	} else {
		printf("RRT-Connect failed to find a path.\n");
		*plan = NULL;
		*planlength = 0;
	}
}
//*******************************************************************************************************************//
//                                                                                                                   //
//                                           RRT STAR IMPLEMENTATION                                                 //
//                                                                                                                   //
//*******************************************************************************************************************//

// Find the neighboring nodes within a given radius
void findNeighbors(RRTNode** tree, int treeSize, double* newConfig, int numofDOFs, double radius, RRTNode** neighbors, int* numNeighbors) {
    *numNeighbors = 0;
    for (int i = 0; i < treeSize; i++) {
        if (calculateCost(tree[i]->config, newConfig, numofDOFs) < radius) {
            neighbors[*numNeighbors] = tree[i];
            (*numNeighbors)++;
        }
    }
}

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

    int maxIterations = 100000;
    double stepSize = PI / 10;  // Step size for steering
    double radius = PI / 3;     // Radius for rewiring
	double goalBias = 0.1;  // Goal bias probability 

	srand(time(NULL));

    // Initialize the tree with the start node
    RRTNode** tree = (RRTNode**) malloc(maxIterations * sizeof(RRTNode*));
    tree[0] = (RRTNode*) malloc(sizeof(RRTNode));
    tree[0]->config = (double*) malloc(numofDOFs * sizeof(double));
    for (int i = 0; i < numofDOFs; i++) {
        tree[0]->config[i] = armstart_anglesV_rad[i];
    }
    tree[0]->parent = NULL;
    tree[0]->cost = 0.0;
    int treeSize = 1;

    bool goalReached = false;
    RRTNode* goalNode = NULL;

    for (int iter = 0; iter < maxIterations; iter++) {
        // Sample a random configuration
        double* randConfig = (double*) malloc(numofDOFs * sizeof(double));
        
		// Step 1: Sample a random configuration with goal bias
        if ((double)rand() / RAND_MAX < goalBias) {
            // Bias towards the goal configuration
            for (int i = 0; i < numofDOFs; i++) {
                randConfig[i] = armgoal_anglesV_rad[i];
            }
        } else {
            // Generate a random configuration
            generateRandomConfig(randConfig, numofDOFs);
        }


        // Find the nearest node in the tree
        RRTNode* nearestNode = findNearestNode(tree, treeSize, randConfig, numofDOFs);

        // Steer towards the random configuration
        double* newConfig = (double*) malloc(numofDOFs * sizeof(double));
        steer(nearestNode->config, randConfig, newConfig, numofDOFs, stepSize);

        // Check if the new configuration is valid
        if (IsValidArmConfiguration(newConfig, numofDOFs, map, x_size, y_size)) {
            // Create a new node
            RRTNode* newNode = (RRTNode*) malloc(sizeof(RRTNode));
            newNode->config = newConfig;
            newNode->parent = nearestNode;
            newNode->cost = nearestNode->cost + calculateCost(nearestNode->config, newConfig, numofDOFs);
            tree[treeSize++] = newNode;

            // Check if the new node is close to the goal
            if (calculateCost(newConfig, armgoal_anglesV_rad, numofDOFs) < 1e-3) { //changed to 1e-3 from step size
                goalReached = true;
                goalNode = newNode;
                break;
            }

            // Rewiring: Find neighbors and attempt to rewire
            RRTNode* neighbors[treeSize];
            int numNeighbors = 0;
            findNeighbors(tree, treeSize, newConfig, numofDOFs, radius, neighbors, &numNeighbors);

            for (int i = 0; i < numNeighbors; i++) {
                double costThroughNewNode = newNode->cost + calculateCost(newNode->config, neighbors[i]->config, numofDOFs);
                if (costThroughNewNode < neighbors[i]->cost) {
                    neighbors[i]->parent = newNode;
                    neighbors[i]->cost = costThroughNewNode;
                }
            }
        }

        free(randConfig);  // Clean up the random config
    }

    if (goalReached) {
		// Reconstruct the plan by tracing back from the goal
		*planlength = 0;
		RRTNode* currentNode = goalNode;
		
		// Step 1: Count the number of nodes in the path
		while (currentNode != NULL) {
			(*planlength)++;
			currentNode = currentNode->parent;
		}

		// Step 2: Allocate memory for the plan
		*plan = (double**) malloc((*planlength) * sizeof(double*));

		// Step 3: Trace back from the goal and store nodes in a temporary array
		double** tempPlan = (double**) malloc((*planlength) * sizeof(double*));
		currentNode = goalNode;
		int idx = 0;
		while (currentNode != NULL) {
			tempPlan[idx] = (double*) malloc(numofDOFs * sizeof(double));
			for (int j = 0; j < numofDOFs; j++) {
				tempPlan[idx][j] = currentNode->config[j];
			}
			currentNode = currentNode->parent;
			idx++;
		}

		// Step 4: Copy the temporary array into the plan in reverse order
		for (int i = 0; i < *planlength; i++) {
			(*plan)[i] = tempPlan[*planlength - 1 - i];
		}
        cout << "RRT Star found a path to the goal with path length" << *planlength << endl;
        cout << "Number of nodes in Tree: " << treeSize << "\n" << endl;

	} else {
		printf("RRT-Star failed to find a path.\n");
		*plan = NULL;
		*planlength = 0;
	}
}

//*******************************************************************************************************************//
//                                                                                                                   //
//                                              PRM IMPLEMENTATION                                                   //
//                                                                                                                   //
//*******************************************************************************************************************//

struct GraphNode {
    double* q;   // Configuration (joint angles)
    double cost;
    vector<GraphNode*> neighbors; // Neighboring nodes in the graph
    GraphNode(double* q, double cost = INFINITY) : q(q), cost(cost) {}
};

double gen_rand_num(double lower_bound, double upper_bound) {
	std::random_device rd;
	std::mt19937 gen(rd());
	std::uniform_real_distribution<> dis(lower_bound, upper_bound);
	return dis(gen);
}

double* gen_rand_config(int numofDOFs, double* map, int x_size, int y_size) {
    double* q = new double[numofDOFs];

    for (int i = 0; i < numofDOFs; i++) {
        q[i] = gen_rand_num(0, 2*PI);
    }

	return q;
}

double configDistance(double* q1, double* q2, int numJoints) {
	double dist = 0;
	for (int i = 0; i < numJoints; i++) {
        // double diff = fabs(q1[i] - q2[i]);
		dist += pow(q1[i] - q2[i], 2);
        // dist += fmin(diff, fabs(2*PI - diff));
	}
	return sqrt(dist);
    // return dist;
}

bool IsValidInterplolation(double* q1, double* q2, int numJoints, double* map, int x_size, int y_size, double step) {
    double dist = configDistance(q1, q2, numJoints);
    double* q = new double[numJoints];
    for (double t = 0; t < dist; t += step) {
        for (int i = 0; i < numJoints; i++) {
            q[i] = q1[i] + t/dist * (q2[i] - q1[i]);
        }
        if (!IsValidArmConfiguration(q, numJoints, map, x_size, y_size)) {
            return false;
        }
    }
    return true;
}

// Function to connect nearby nodes in the roadmap
void connectGraphNodes(GraphNode* node, vector<GraphNode*>& G, int numJoints, double* map, int x_size, int y_size, double connection_radius, double step) {
	// Iterate through all nodes in the roadmap
	for (GraphNode* neighbor : G) {
		// Skip the same node
		// Check if the distance between the nodes is less than the connection radius
		if (node != neighbor && configDistance(node->q, neighbor->q, numJoints) < connection_radius) {
            if (IsValidInterplolation(node->q, neighbor->q, numJoints, map, x_size, y_size, step)) {
                node->neighbors.push_back(neighbor);
                neighbor->neighbors.push_back(node);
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
        // cout << "Exploring node with config: ";
        // for (int i = 0; i < numofDOFs; i++) {
        //     cout << current->q[i] << " ";
        // }
        // cout << endl;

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
                // cout << "Updating neighbor: ";
                // for (int i = 0; i < numofDOFs; i++) {
                //     cout << neighbor->q[i] << " ";
                // }
                // cout << " with dist: " << alt << endl;
            }
        }
    }
    return {}; // Return empty path if no path found
}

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

    int numofsamples = (int)1e5;
	double connection_radius = 1.0; // Maximum connection distance
    double goal_bias = 0.1;  // Probability of sampling the goal
    double step = 0.1;

	// Step 1: Build Roadmap (Sample valid configurations and connect them)
    vector<GraphNode*> G;

	// Add the start and goal as nodes in the roadmap
    GraphNode* startNode = new GraphNode(armstart_anglesV_rad, 0);
    GraphNode* goalNode = new GraphNode(armgoal_anglesV_rad);
    G.push_back(startNode);
    G.push_back(goalNode);

	// Add random samples to the roadmap which are collision-free
	for (int i = 0; i < numofsamples; i++) {
        double* q_rand;

		if (((double)rand() / RAND_MAX) < goal_bias) {
            q_rand = armgoal_anglesV_rad;  // Use the goal configuration
        } else {
            q_rand = gen_rand_config(numofDOFs, map, x_size, y_size);
			if (q_rand && IsValidArmConfiguration(q_rand, numofDOFs, map, x_size, y_size)) {
                G.push_back(new GraphNode(q_rand));
            } else {
                cout << "Invalid configuration generated \nAttempting to generate again... " << endl;
                continue;   
            }
        }
    }

	cout << "Samples generated: "<< G.size() << endl;

	// Step 2: Connect nearby nodes in the roadmap
	for (GraphNode*& node : G) {
    	connectGraphNodes(node, G, numofDOFs, map, x_size, y_size, connection_radius, step);
	}
	cout << "Roadmap generated with nodes: " << G.size() << endl;

	// Step 3: Perform graph search to find a path from start to goal
    vector<GraphNode*> path = graphSearch(startNode, goalNode, numofDOFs, G);

    // Step 4: Store the result
    if (!path.empty()) {
		cout << "Path found via PRM" << endl;
		cout << "Number of nodes:" << G.size() << endl;
		cout << "Path length: " << path.size() << endl;
        *planlength = path.size();
        *plan = (double**)malloc(*planlength * sizeof(double*));
        for (int i = 0; i < *planlength; i++) {
            (*plan)[i] = path[i]->q;
        }
    } else {
        cout << "Failed to find a path to the goal via PRM." << endl;
        cout << "Attempting to plan using default planner..." << endl;
        // planner(map, x_size, y_size, armstart_anglesV_rad, armgoal_anglesV_rad, numofDOFs, plan, planlength);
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
