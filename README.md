# A* vs. Dijkstra for Grid-Based Path Planning (MATLAB)

A complete, self-contained MATLAB project comparing A* and Dijkstra on grid maps with obstacles.

## Requirements
- MATLAB R2016b or newer is recommended (the main script uses local functions).
- No toolboxes are required.
- Uses 8-connected movement by default, with diagonal corner-cutting prohibited.

## Run
1. Extract the ZIP folder.
2. Open the folder in MATLAB (set it as the Current Folder).
3. Run `main.m`.
4. The script creates:
   - Figure 1: example map and both paths
   - Figure 2: runtime comparison
   - Figure 3: path-length comparison
   - Figure 4: expanded-node comparison
   - `results_summary.csv`: measurements from repeated scenarios

## Project structure
- `main.m`: runs all experiments, plots results, exports CSV.
- `astar.m`: A* pathfinding.
- `dijkstra.m`: Dijkstra pathfinding.
- `grid_neighbors.m`: shared legal-neighbor and movement-cost function.
- `reconstruct_path.m`: rebuilds a path from parent pointers.
- `make_scenarios.m`: creates deterministic test maps.
- `path_length.m`: computes geometric path length.
- `plot_paths.m`: visualizes a map and the two paths.

## Experimental design
Four deterministic maps are tested:
1. Sparse obstacles
2. Dense random obstacles
3. Wall with a gap
4. Maze-like barriers

Both algorithms use identical movement rules and costs. The reported metrics are:
- elapsed wall-clock time (measured with `tic`/`toc`; can vary between runs),
- path length in grid-cell units,
- number of expanded nodes.

For fairness, each algorithm is run once as a warm-up and then repeated. The median measured time is reported. Runtime is affected by the computer, MATLAB version, and system load.

## Algorithm notes
- Dijkstra prioritizes the lowest accumulated path cost `g`.
- A* prioritizes `f = g + h`, where `h` is the octile-distance heuristic for 8-connected movement.
- Diagonal moves are disallowed when they would cut through the corner of an obstacle.
- Both algorithms use the same movement costs: 1 for horizontal/vertical and sqrt(2) for diagonal.
- With these matching assumptions, both should return an optimal path if one exists. Their selected paths may differ in shape when multiple equal-cost shortest paths exist.
- "Expanded nodes" counts nodes removed from the priority queue and processed, excluding stale duplicate queue entries.

## Important limitations
This is grid-based algorithm simulation, not a physics-based robot simulation. It does not model robot size, wheel dynamics, sensor uncertainty, or real-time replanning. Those can be added as extensions.
