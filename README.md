Heuristic-based Complete Coverage Path Planning
1. Overview

This project implements a heuristic-based approach to Complete Coverage Path Planning (CCPP) for a mobile robot operating in a grid-based environment.

The main objective is to generate a collision-free path that allows the robot to visit and cover all reachable free cells in an environment.

The project focuses on an online coverage setting, where the robot gradually discovers the environment through its sensor instead of knowing the entire map in advance.

2. Problem Description

Given a grid-based environment containing:

Free cells that the robot can move through.
Obstacle cells that cannot be traversed.
An initial position of the robot.

The robot must generate a path that covers all reachable free cells.

Let:

C_free be the set of free cells.
C_acc be the set of reachable free cells.
C_covered be the set of cells already covered by the robot.

The coverage task is considered complete when:

C_acc ⊆ C_covered

The project considers the following challenges:

The environment may initially be unknown.
The robot has limited sensing capability.
Obstacles may create unexplored regions or holes.
The robot may need to backtrack to previously visited regions.
The generated path should avoid unnecessary movement.
3. Project Objectives

The project aims to:

Model the environment using a 2D grid map.
Simulate a robot with limited sensing capability.
Discover the environment during navigation.
Generate a complete coverage path.
Detect uncovered reachable regions ("holes").
Plan paths to unexplored regions.
Use heuristic-based motion to improve coverage efficiency.
Evaluate the generated path using quantitative metrics.
Visualize the robot's movement and coverage process.
4. System Architecture

The system is divided into five main components:

                    +----------------+
                    |    main.py     |
                    +-------+--------+
                            |
          +-----------------+------------------+
          |                 |                  |
          v                 v                  v
   +-------------+   +-------------+   +-------------+
   | Environment |   |    Robot    |   |  Coverage   |
   +-------------+   +-------------+   +-------------+
          |                 |                  |
          |                 |          +-------+-------+
          |                 |          |       |       |
          |                 |          v       v       v
          |                 |       Adaptive  Hole   Backtracking
          |                 |       Motion   Detection
          |                 |                  |
          +-----------------+------------------+
                            |
                            v
                     +-------------+
                     |  Planning   |
                     +-------------+
                       |         |
                       v         v
                      BFS    Theta*
                            |
                            v
                    +---------------+
                    |  Evaluation   |
                    +---------------+
                            |
                            v
                    +---------------+
                    | Visualization |
                    +---------------+
5. Project Structure
acm_project/
│
├── main.py
│
├── environment/
│   ├── grid_map.py
│   └── scenarios.py
│
├── robot/
│   ├── robot.py
│   └── sensor.py
│
├── coverage/
│   ├── adaptive_motion.py
│   ├── hole_detector.py
│   ├── hole_coverage.py
│   └── backtracking.py
│
├── planning/
│   ├── bfs.py
│   └── theta_star.py
│
├── evaluation/
│   └── metrics.py
│
└── visualization/
    └── plotter.py
main.py

The entry point of the project.

It is responsible for:

Creating the environment.
Initializing the robot.
Running the coverage algorithm.
Collecting evaluation results.
Displaying the final visualization.
environment/

Responsible for representing and generating the environment.

grid_map.py

Defines the grid map and its properties, such as:

Free cells.
Obstacle cells.
Unknown cells.
Map boundaries.
Neighboring cells.
scenarios.py

Contains predefined environments used for experiments.

Example scenarios may include:

Simple open environments.
Environments with obstacles.
Narrow passages.
Environments containing holes.
Complex obstacle configurations.
robot/

Contains the robot model and sensing mechanism.

robot.py

Represents the robot and manages:

Current position.
Movement.
Visited cells.
Covered cells.
Robot trajectory.
sensor.py

Simulates the robot's sensing capability.

The sensor is responsible for revealing information about nearby cells as the robot moves through the environment.

coverage/

Contains the main coverage algorithms.

adaptive_motion.py

Implements the main heuristic-based adaptive motion strategy.

The robot selects its next movement based on the current state of the environment and coverage information.

hole_detector.py

Detects uncovered reachable regions that have been separated from the robot's current coverage area.

These regions are treated as potential holes that still need to be covered.

hole_coverage.py

Handles the process of reaching and covering detected holes.

It uses path planning algorithms from the planning/ module when necessary.

backtracking.py

Provides mechanisms for returning to previously visited cells or regions when the robot needs to reach another unexplored area.

planning/

Contains path-planning algorithms used by the coverage system.

bfs.py

Implements Breadth-First Search (BFS) for finding a path between two cells in the grid.

BFS is useful when:

The environment is represented as a grid.
Each movement has the same cost.
A shortest path in terms of number of cells is required.
theta_star.py

Implements the Theta* path-planning algorithm.

Theta* can generate paths that are less constrained by the grid structure than traditional grid-based search algorithms.

It can therefore be used as an alternative path planner when appropriate.

evaluation/
metrics.py

Calculates performance metrics for the generated coverage path.

Possible metrics include:

Coverage rate.
Path length.
Number of visited cells.
Number of repeated cells.
Number of turns.
Execution time.
visualization/
plotter.py

Provides visualization of:

The environment.
Obstacles.
Free cells.
Unknown cells.
Robot position.
Robot trajectory.
Covered cells.

The visualization is used to analyze whether the generated path successfully covers the environment.