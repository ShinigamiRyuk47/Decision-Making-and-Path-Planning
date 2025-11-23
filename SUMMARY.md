# Decision Making and Path Planning - Repository Summary

## Overview
This repository contains coursework for **16-782: Planning and Decision Making in Robotics**, implementing various planning algorithms across three homework assignments. The implementations cover grid-based search, sampling-based motion planning, and task planning.

## Repository Structure

```
Decision-Making-and-Path-Planning/
├── 16782-HW1/          # Grid-based Path Planning
├── 16782-HW2/          # Sampling-based Motion Planning
└── 16782-HW3/          # Task and Motion Planning
```

## Homework Assignments

### HW1: Grid-based Path Planning
**Location**: `16782-HW1/code/`

**Implemented Algorithms**:
- A* Search with optimized heuristics
- Custom cost functions for 8-directional movement
- Octile distance heuristic for improved performance

**Key Features**:
- Grid-based navigation in 2D environments
- Collision detection and obstacle avoidance
- Path reconstruction and visualization
- Diagonal movement support with cost 2, straight movement with cost 1

**Files**:
- `src/planner.cpp`: Main planner implementation
- `scripts/visualizer.py`: Path visualization tools

---

### HW2: Sampling-based Motion Planning
**Location**: `16782-HW2/code/`

**Implemented Algorithms**:
1. **RRT (Rapidly-exploring Random Trees)**: Basic sampling-based planner
2. **RRT-Connect**: Bi-directional RRT for faster convergence
3. **RRT***: Asymptotically optimal variant with rewiring
4. **PRM (Probabilistic Roadmap)**: Multi-query motion planning

**Key Features**:
- Configuration space planning for robotic arms
- Multi-degree-of-freedom (DOF) support
- Collision checking in C-space
- KD-tree data structures for efficient nearest neighbor queries
- Path smoothing and optimization

**Files**:
- `src/planner.cpp`: All four planner implementations (46K+ lines)
- `src/verifier.cpp`: Solution verification
- `src/gen_start-goal_pairs.cpp`: Test case generation
- `scripts/visualizer.py`: Arm configuration visualization

---

### HW3: Task and Motion Planning
**Location**: `16782-HW3/code/`

**Implemented Features**:
- PDDL-like task planning framework
- Automated action grounding
- State-space search with A* algorithm
- Support for complex predicates and conditions

**Planning Domains**:
1. **Blocks World**: Classic block stacking problem
2. **Blocks Triangle**: Pyramid configuration challenges
3. **Tower of Hanoi**: Multi-disk transfer puzzle (3 disks, 3 pegs)
4. **Fire Extinguisher**: Custom domain

**Key Components**:
- `GroundedCondition`: Represents predicates with arguments
- `GroundedAction`: Instantiated actions with preconditions and effects
- `Env`: Environment parser and state manager
- A* search with custom heuristics for plan generation

**Recent Development** (Latest commits):
- Tower of Hanoi environment refinement
- Action precondition and effect optimization
- A* algorithm integration (mode 0 and mode 3)
- Performance timing with chrono library
- Debug output cleanup

**Environment File Format** (e.g., `TowerOfHanoi.txt`):
```
Symbols: D1, D2, D3, Peg1, Peg2, Peg3
Initial conditions: On(D1, Peg1), On(D2, D1), On(D3, D2), ...
Goal conditions: On(D1, Peg3), On(D2, D1), On(D3, D2)
Actions: MoveFromPegToPeg(x, y, z), MoveFromPegToDisk(x, y, z), ...
```

**Files**:
- `src/planner.cpp`: Task planner implementation (37K lines)
- `envs/*.txt`: Problem domain definitions

---

## Technical Stack

**Languages**: C++, Python (for visualization)

**Build System**: CMake

**Libraries**:
- Standard C++ libraries (STL)
- Math libraries for distance calculations
- Chrono for performance measurement
- Python matplotlib for visualization (HW1, HW2)

**Key Algorithms**:
- Graph search (A*, Dijkstra concepts)
- Sampling-based planning (RRT family, PRM)
- Automated planning (state-space search)
- KD-trees for spatial queries

## Development Workflow

**Build Process**:
```bash
cd code/build
cmake ..
make
```

**Execution** (HW2 example):
```bash
./planner map1.txt 5 1.57,0.78,1.57,0.78,1.57 0.392,2.35,3.14,2.82,4.71 0 output.txt
# Arguments: map, DOFs, start_config, goal_config, planner_id, output
```

**Planner IDs** (HW2):
- 0: RRT
- 1: RRT-Connect
- 2: RRT*
- 3: PRM

## Recent Activity

The most recent work (as of last commits) focuses on:
1. Refining Tower of Hanoi problem formulation
2. Optimizing action definitions and preconditions
3. Integrating A* search modes
4. Performance profiling and debugging
5. Environment file simplification

## Documentation

Each homework includes:
- PDF problem statements (`16782_fall24_HWX.pdf`)
- Solution write-ups (`avbharam.pdf`)
- Code submissions (`.zip` files)
- Additional reference materials (e.g., `KD_trees.pdf` for HW2)

## Key Achievements

- **HW1**: Efficient grid-based pathfinding with optimized heuristics
- **HW2**: Complete sampling-based planning suite for high-DOF robots
- **HW3**: Automated task planning with complex domain support

## Current Branch
Working on: `claude/create-summary-01MXK1MtPpsUK4L88zDetKoP`

---

**Author**: avbharam
**Course**: 16-782 Planning and Decision Making in Robotics
**Institution**: Carnegie Mellon University (inferred)
**Semester**: Fall 2024
