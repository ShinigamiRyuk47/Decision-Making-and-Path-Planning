import numpy as np
import pdb
import argparse
import subprocess # For executing c++ executable
import pandas as pd
from timeit import default_timer as timer

plannerList = ["RRT", "RRTCONNECT", "RRTSTAR", "PRM"]

###############################################################
################### Util Functions Below ######################

def convertPIs(aString):
    """ Input: A comma seperated string like "pi/2,pi/4,pi/2,pi/4,pi/2,"
            or 1.2,4,5.3 etc
    Output: string replacing the pis 1.57079,...,...
    """
    if aString[-1] == ",":  # Remove training comma if there is one
        aString = aString[:-1]
    aString = aString.replace("pi", "3.141592") # Replace pi with 3.14... if needed
    vecOfStrings = aString.split(",")
    ans = []
    for anExpression in vecOfStrings:
        ans.append(str(eval(anExpression))) # Evaluate expressions if needed
    return ans

###############################################################
################### Main Functions Below ######################


def graderMain(executablePath, gradingCSV):
    problems = [["map2.txt", "1.31155,1.28681,4.57257", "0.920352,2.11184,0.609039"],
    ["map2.txt", "1.66508,2.404,0.465592", "1.5901,1.4773,0.15145"],
    ["map2.txt", "1.61262,6.12987,2.59086", "1.11356,4.01661,0.312277"],
    ["map2.txt", "0.886651,0.302385,1.74962", "0.599113,3.09696,1.00235"],
    ["map2.txt", "1.03663,2.34718,5.69797", "1.50818,5.82403,2.10195"],
    ["map2.txt", "1.86242,1.02577,4.79079,2.18476", "1.87468,2.41518,0.737279,3.41295"],
    ["map2.txt", "1.71407,5.99412,0.225602,2.24181", "1.32653,1.36304,4.56723,2.34237"],
    ["map2.txt", "1.7419,1.12784,4.75295,1.19208", "1.63144,1.93266,1.20643,4.99348"],
    ["map2.txt", "1.65597,0.976157,5.26201,6.12709", "0.832895,6.02287,3.19093,0.317616"],
    ["map2.txt", "1.33668,0.729425,1.39613,0.157862", "1.26646,2.03878,5.2979,4.60424"],
    ["map2.txt", "1.32943,0.766711,1.27541,5.75389", "0.896802,1.38914,1.88413,1.40182"],
    ["map2.txt", "0.846586,0.535456,1.9855,3.39253", "1.12467,1.17825,0.963984,5.05252"],
    ["map2.txt", "0.529636,5.75678,0.970393,2.32644", "0.000991358,1.48023,3.03944,6.20251"],
    ["map2.txt", "1.75545,0.456218,2.81812,3.59895", "0.386421,2.19119,1.76665,4.22606"],
    ["map2.txt", "1.7433,1.82661,6.06997,3.44942", "1.01508,1.86416,1.66282,0.870709"],
    ["map2.txt", "0.379432,3.00087,1.55777,2.85085,5.22622", "0.161063,1.97264,3.16577,0.381352,2.30348"],
    ["map2.txt", "1.01793,2.38626,2.32516,3.46402,0.441966", "0.446058,2.27148,1.59297,2.99861,1.04541"],
    ["map2.txt", "1.61433,0.288305,4.02281,0.118069,0.242437", "0.826993,0.450455,1.40116,3.28855,4.43725"],
    ["map2.txt", "0.801194,3.45479,0.218888,1.95262,4.92711", "1.42659,1.92087,0.233422,4.77913,1.33905"],
    ["map2.txt", "1.4298,1.39002,0.820568,2.99557,1.91013", "1.78754,1.17672,2.71086,4.54537,0.470542"]]
    
    
    scores = []
    # for aPlanner in [0, 1, 2, 3]:
    for aPlanner in [1]:
        print("\nTESTING " + plannerList[aPlanner] + "\n")
        for i, data in enumerate(problems):
            inputMap, startPos, goalPos = [*data]
            numDOFs = len(startPos.split(","))
            outputSolutionFile = "../output/grader_out/tmp.txt"
            commandPlan = "{} {} {} {} {} {} {}".format(
                executablePath,
                inputMap, numDOFs, startPos, goalPos,
                aPlanner, outputSolutionFile)
            print("EXECUTING: " + str(commandPlan))
            commandVerify = "./../build/verifier {} {} {} {} {}".format(
                inputMap, numDOFs, startPos, goalPos,
                outputSolutionFile)
            print("EXECUTING: " + str(commandVerify))
            try:
                start = timer()
                subprocess.run(commandPlan.split(" "), check=True) # True if want to see failure errors
                timespent = timer() - start
                returncode = subprocess.run(commandVerify.split(" "), check=False).returncode
                if returncode != 0:
                    print("Returned an invalid solution")
                
                ### Calculate the cost from their solution
                with open(outputSolutionFile) as f:
                    line = f.readline().rstrip()  # filepath of the map
                    solution = []
                    for line in f:
                        solution.append(line.split(",")[:-1]) # :-1 to drop trailing comma
                    solution = np.asarray(solution).astype(float)
                    numSteps = solution.shape[0]

                    ## Cost is sum of all joint angle movements
                    difsPos = np.abs(solution[1:,]-solution[:-1,])
                    cost = np.minimum(difsPos, np.abs(2*np.pi - difsPos)).sum()

                    success = returncode == 0
                    scores.append([aPlanner, inputMap, i, numSteps, cost, timespent, success])
            
                ### Visualize their results
                commandViz = "python visualizer.py ../output/grader_out/tmp.txt --gifFilepath=../output/grader_out/grader_{}{}.gif".format(plannerList[aPlanner], i)
                commandViz += " --incPrev=1"
                subprocess.run(commandViz.split(" "), check=True) # True if want to see failure errors
            except Exception as exc:
                print("Failed: {} !!".format(exc))
                scores.append([aPlanner, inputMap, i, -1, -1, timespent, False])

    ### Save all the scores into a csv to compute overall grades
    df = pd.DataFrame(scores, columns=["planner", "mapName", "problemIndex", "numSteps", "cost", "timespent", "success"])
    df.to_csv(gradingCSV, index=False)
            

if __name__ == "__main__":
    graderMain("./../build/planner", "../output/grader_out/grader_results.csv")