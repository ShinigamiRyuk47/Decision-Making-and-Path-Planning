import numpy as np 
import matplotlib.pyplot as plt 
from matplotlib.animation import FuncAnimation
import sys
import os  # This is required to handle the map file name

def parse_mapfile(filename):
    with open(filename, 'r') as file:
        assert file.readline().strip() == 'N', "Expected 'N' in the first line"
        x_size, y_size = map(int, file.readline().strip().split(','))
        
        assert file.readline().strip() == 'C', "Expected 'C' in the third line"
        collision_threshold = int(file.readline().strip())
        
        assert file.readline().strip() == 'R', "Expected 'R' in the fifth line"
        robotX, robotY = map(int, file.readline().strip().split(','))

        assert file.readline().strip() == 'T', "Expected 'T' in the seventh line"
        target_trajectory = []
        line = file.readline().strip()
        while line != 'M':
            x, y = map(float, line.split(','))
            target_trajectory.append({'x': x, 'y': y})
            line = file.readline().strip()
        
        costmap = []
        for line in file:
            row = list(map(float, line.strip().split(',')))
            costmap.append(row)
        
        costmap = np.asarray(costmap).T
    
    return x_size, y_size, collision_threshold, robotX, robotY, target_trajectory, costmap

def parse_robot_trajectory_file(filename):
    robot_trajectory = []
    with open(filename, 'r') as file:
        for line in file:
            t, x, y = map(int, line.strip().split(','))
            robot_trajectory.append({'t': t, 'x': x, 'y': y})
    
    return robot_trajectory

SPEEDUP = 50000

# Global variable to track if it's the last frame
is_last_frame = False

if __name__ == "__main__":
    if len(sys.argv) != 2:
        print("Usage: python visualizer.py <map filename>")
        sys.exit(1)

    # Get the map file name (without extension) to use for saving the image
    map_filename = sys.argv[1]
    map_name_without_extension = os.path.splitext(os.path.basename(map_filename))[0]
    
    x_size, y_size, collision_threshold, robotX, robotY, target_trajectory, costmap = parse_mapfile(map_filename)

    robot_trajectory = parse_robot_trajectory_file('/home/aditya/Desktop/Path Planning/16782_HW1_fall24_v1/16782-HW1/code/output/robot_trajectory.txt')

    fig, ax = plt.subplots()
    
    ax.imshow(costmap)
    
    line1, = ax.plot([], [], lw=2, marker='o', color='b', label='robot')
    line2, = ax.plot([], [], lw=2, marker='o', color='r', label='target')
    
    def init():
        line1.set_data([], [])
        line2.set_data([], [])
        return line1, line2
    
    def update(frame):
        global is_last_frame
        # Update robot trajectory
        line1.set_data([p['x'] for p in robot_trajectory[:frame+1]], [p['y'] for p in robot_trajectory[:frame+1]])
        
        # Update target trajectory based on the current time step
        t = robot_trajectory[frame+1]['t']
        line2.set_data([p['x'] for p in target_trajectory[:t]], [p['y'] for p in target_trajectory[:t]])
        
        # Check if this is the last frame
        if frame == len(robot_trajectory) - 2:
            is_last_frame = True
        
        # Control the speed of animation
        plt.pause((robot_trajectory[frame+1]['t']-robot_trajectory[frame]['t'])/SPEEDUP)
        
        return line1, line2
    
    ani = FuncAnimation(fig, update, frames=len(robot_trajectory)-1, init_func=init, blit=False, interval=1)

    plt.legend()
    
    # Save the final frame as a PNG image after the animation completes
    def save_final_frame(*args):
        if is_last_frame:
            save_filename = f"{map_name_without_extension}.png"  # Save as map name with .png extension
            plt.savefig(save_filename)
            print(f"Final frame saved as '{save_filename}'.")

    ani._stop = save_final_frame  # Set the stop callback to save the frame

    plt.show()
