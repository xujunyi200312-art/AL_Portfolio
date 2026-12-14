# Robot Vacuum Coverage Planning: When Shorter Is Not Faster

**Algorithms (DCCS 309) · Fall 2026 · Individual Portfolio**  
**Student:** XU JUNYI · **Team:** B3 (Song Jeong-hun and XU JUNYI)

[Team B3 presentation video / demo](https://www.youtube.com/watch?v=uhcsxxtnsCY) · [Shared project source](https://github.com/seu030102-bit/Algorithm/tree/8d4447131307461964ef2272571221e029871666) · [Presentation slides](https://github.com/seu030102-bit/Algorithm/blob/8d4447131307461964ef2272571221e029871666/presentation/B3_PPT.pdf)

## 1. Motivation and problem

A robot vacuum needs to clean a room rather than simply reach a destination. In a room with furniture or several connected rooms, it must visit enough positions for its brush to cover reachable floor samples, avoid obstacles and return to its dock. A short route is not necessarily a fast route because changes in heading also consume time.

The B3 project asks three questions: whether region decomposition reduces repeated travel, whether turn costs change route choices, and how an estimated map affects real coverage. This portfolio reviews the shared project and adds a small reproducible experiment focused on the cost of connecting two positions. The shared project results and the supplementary experiment are identified separately below.

## 2. Model and algorithms

The team represents a floor as a four-neighbor grid. The grid spacing is 0.15 m, the circular robot radius is 0.18 m, and the cleaning width is 0.36 m. The robot's body must not intersect an obstacle. A sample counts as cleaned when the brush covers it, even if the center does not visit the sample. Unreachable samples are excluded from the cleanable-area denominator and reported separately.

The estimated task time is

`T = distance / 0.25 + number_of_quarter_turns × 1 second`.

A 180-degree turn counts as two quarter-turns. Initial heading is free. These parameters are simulation assumptions rather than measured product specifications.

### BFS and orientation-aware A*

Breadth-first search (BFS) explores positions by increasing edge distance. On an unweighted graph it can find the nearest target or a minimum-step path. One BFS takes O(V + E) time and O(V) auxiliary space, where V is the number of traversable positions and E the number of graph edges.

A* uses a priority queue ordered by `g + h`: the cost already spent plus an estimate of the cost remaining. The team adds heading to the state `(row, column, heading)` because arriving at the same position facing different directions changes the cost of the next move. The heuristic is Manhattan distance multiplied by movement time per grid step. By ignoring obstacles and nonnegative turn costs it is a lower bound on the remaining cost. A single connection can be solved optimally under this cost model; it does not guarantee an optimal order for cleaning every region.

There are at most four regular heading states per position. A binary-heap implementation has worst-case time O((V + E) log V) and space O(V + E) for one connection; the heuristic may reduce actual search work. The full coverage planner calls this search repeatedly, so this is not the time complexity of an entire cleaning tour.

### Region decomposition and sweep strategies

| Strategy | Main idea | Trade-off |
|---|---|---|
| Nearest unclean (`nearest`) | BFS chooses a useful nearby position; A* connects to it. | Flexible around obstacles, but can repeat travel. |
| Whole-map sweep (`sweep`) | Follow horizontal lanes across the floor. | Simple and efficient in open layouts, but broken strips can be expensive to connect. |
| Decomposed sweep (`decomposed`) | Sweep connected regions separately. | Useful when a layout splits into rooms; extra inter-region moves can reduce the benefit. |
| Direction choice (`decomposed_auto`) | Evaluate eight local sweep candidates per region (axis, lane order and initial direction). | More planning work; locally good choices need not form a globally optimal tour. |

The Boustrophedon-style decomposition follows continuous traversable intervals in successive scan rows. One-to-one connections continue the same region; split and merge events start new regions. The team's implementation reports O(V log V + E) for decomposition, including sorting. All four strategies include repair of missed cleanable samples and return to the starting dock.

## 3. Industry context

Commercial robot vacuums illustrate why mapping and systematic coverage matter. LG describes zone-based zigzag cleaning, and Roborock describes laser sensing, SLAM, S-pattern cleaning and dock return. The team uses these publicly described behaviors as motivation, not as evidence about the manufacturers' internal source code or exact algorithms. The academic basis for decomposition is Choset and Pignon's Boustrophedon coverage method.

## 4. Shared team demonstration and results

The original experiments used four layouts (rectangle, L-shape, furnished and multi-room), each with three size variants. The main comparison includes 12 maps × 4 strategies × 3 repeats = 144 runs. Twelve additional runs vary the planning turn cost, giving 156 runs. The routes are deterministic; repetition is used to summarize computation time, not to estimate a random success probability.

The table below is drawn from the team's [benchmark report](https://github.com/seu030102-bit/Algorithm/blob/8d4447131307461964ef2272571221e029871666/results/benchmark/REPORT.md). It reports estimated cleaning time in seconds, including repair and dock return; all entries cover 100% of the cleanable samples in the perfect-map experiment.

| Base layout | Nearest | Whole-map sweep | Decomposed | Direction choice |
|---|---:|---:|---:|---:|
| Rectangle | 544.8 | 362.0 | 362.0 | 362.0 |
| L-shape | 408.4 | 301.2 | 301.2 | 311.4 |
| Furnished | 499.8 | 505.2 | 539.0 | 534.0 |
| Multi-room | 570.8 | 615.2 | 479.2 | 455.6 |

On the multi-room map, direction choice reduces estimated time by `(615.2 − 455.6) / 615.2 = 25.94%` compared with the whole-map sweep. In contrast, the nearest strategy is fastest on the furnished base map, and decomposition adds no benefit on the rectangle base map. These examples show why map structure and connection cost matter more than choosing a single universally best strategy.

### Turn-cost ablation

On the furnished base map, the team compared two paths under the same evaluation cost:

| Planning turn cost | Distance (m) | Quarter-turns | Estimated time (s) |
|---|---:|---:|---:|
| Ignored | 108 | 173 | 605 |
| Included | 111 | 90 | 534 |

The second route is 3 m longer, which adds 12 seconds at 0.25 m/s, but saves 83 seconds of turning. The net saving is 71 seconds (11.74%). A distance-only objective therefore misses an important part of the modeled task cost.

### SLAM extension

The team also simulates local 2D LiDAR-based simultaneous localization and mapping. The robot predicts its pose using noisy odometry, corrects it by aligning observations with previously observed walls using point-to-line ICP, and updates an occupancy grid. Global loop closure and autonomous exploration are outside the model.

The separate SLAM suite uses two environments and seeds 0, 1 and 7 (six mapping runs). The team reports mean run-level position RMSE falling from 5.23 cm to 1.53 cm. It also reports 48 cleaning routes across ground-truth and estimated maps. Plans can cover 100% of the estimated targets while covering only 88.5–93.1% of the real cleanable area. Missing floor information is not repaired simply by improving the pose estimate. The 24 estimated-map plans had no collisions under these particular tested conditions; this is not a physical safety guarantee.

See the [SLAM documentation](https://github.com/seu030102-bit/Algorithm/blob/8d4447131307461964ef2272571221e029871666/docs/SLAM.md) and [SLAM results](https://github.com/seu030102-bit/Algorithm/blob/8d4447131307461964ef2272571221e029871666/results/slam_benchmark/REPORT.md).

## 5. Supplementary experiment: connecting two points

The independent experiment in this portfolio isolates the connection problem to compare BFS (distance-only), heading-aware Dijkstra (turn-aware, no heuristic), and heading-aware A* (turn-aware, Manhattan heuristic). It uses generated open and alternating-wall grids of sizes 12, 24 and 48, the same start and goal for all methods on each grid, and the team's movement and turn-time assumptions. This is a simplified point-grid model: it does not implement the full circular-body footprint, coverage tour, repair, or SLAM.

[Experiment code](experiments/compare_search.py) · [Raw measured CSV](results/search_comparison.csv) · [Full results](results/search_results.md) · [Execution environment](results/environment.json)

The script checks route validity and uses Dijkstra as a reference for weighted cost. It also enumerates all simple routes on a tiny 3×3 grid as an additional exhaustive reference. Each timing is the median of five executions. [All 90 timing samples](results/timings.csv) record solver time only. Each route is checked after the timer stops. The timer measures computation in milliseconds. The cost model estimates travel in seconds.

<!-- measured:start -->
Latest recorded run: Python 3.13.16, Windows-11-10.0.26200-SP0 (five repeats).

| Map | Size | Dijkstra states | A* states | Weighted cost (s) | Dijkstra median ms | A* median ms |
|---|---:|---:|---:|---:|---:|---:|
| open | 12 | 490 | 60 | 11.8 | 1.8984 | 0.3059 |
| open | 24 | 2170 | 924 | 26.2 | 9.283 | 4.7706 |
| open | 48 | 8986 | 4140 | 55.0 | 39.4626 | 23.8756 |
| alternating_walls | 12 | 179 | 25 | 11.8 | 0.6362 | 0.1211 |
| alternating_walls | 24 | 1199 | 948 | 55.4 | 4.1592 | 3.4818 |
| alternating_walls | 48 | 5831 | 5185 | 229.0 | 21.3093 | 19.9611 |

Exhaustive 3×3 reference: 12 simple paths; minimum cost 3.40 s, matched by A*.
<!-- measured:end -->

![A* reduces state expansions by 87.8%, 57.4% and 53.9% on open grids and 86.0%, 20.9% and 11.1% on alternating-wall grids.](results/expansions.svg)

**Figure 1.** Each bar shows `100 × (1 − A* states / Dijkstra states)` for one map. The script generates this figure from the [same measurements as the table](results/search_comparison.csv). Both searches count the start state and the goal when removed from the queue.

### Interpretation

On all six input cases, A* and Dijkstra return the same minimum modeled cost. On the open 12×12 grid, A* expands fewer heading states than Dijkstra. On the alternating-wall 48×48 grid, its heuristic is less informative because it cannot see the detours, so the reduction in expansions is smaller. At 48 × 48, the reduction drops from 53.9% on the open map to 11.1% with walls (Figure 1). The timing results should be interpreted on the recorded machine; fewer expanded states need not mean lower runtime in every case.

On alternating-wall grids, the BFS path has one more quarter-turn than the weighted paths despite having the same number of steps. The weighted path saves one second under the common cost model. This difference depends on BFS neighbor order (north, east, south, west). Another tie-breaking rule could select a different shortest path. This result illustrates the need to include heading in the state. BFS remains a good choice when all moves have equal cost or when only minimum step count matters. Its position expansion count should not be compared directly with the weighted methods' position-heading expansion counts.

## 6. Reproduce the experiments

### Supplementary experiment (Python 3.10+, standard library only)

From this portfolio directory:

```bash
python experiments/compare_search.py
```

This regenerates both CSV files, Figure 1, environment metadata, Markdown results and measured table above. No third-party libraries are required.

### Original shared project (Python 3.10+, Git)

The complete shared source and original experiment data remain in Team B3's repository, linked at the top. To check them out at the exact version used here, run the following in a separate working directory:

```bash
git clone https://github.com/seu030102-bit/Algorithm.git team-b3-source
cd team-b3-source
git checkout 8d4447131307461964ef2272571221e029871666
python -m pip install -r requirements.txt
python -m unittest discover -s tests -v
python robot_vacuum.py benchmark --quick --repeats 1 --no-plots --output results/portfolio_reproduction
python tools/audit_results.py
```

The quick benchmark uses the base layouts; omit `--quick --repeats 1` for the default full 156-run benchmark. A separate output directory preserves the team's original measurements. For the SLAM extension, use `python slam_benchmark.py` according to the shared documentation. The team reports 36 passing tests; the supplementary experiment is separately checked by its own assertions.

## 7. Limitations and conclusion

The shared project shows that a regular sweep can be a good simple solution, decomposition can help in multi-room layouts, and turn-aware planning can reduce task time even when distance increases. A* provides an optimal connection under the specified cost model, not an optimal full cleaning tour. Selecting eight regional candidates also increases computation time.

Both experiments use discrete simulated maps and fixed assumptions about movement. The full project excludes global SLAM loop closure, dynamic obstacles and actual hardware tests. The supplementary model is even narrower: it studies a point robot traveling from start to goal. Future work could test larger layouts, use more realistic acceleration and battery costs, and evaluate coverage and collision outcomes under changing pose and map errors.

The central lesson is to choose an algorithm according to the objective and the input structure, and to verify the result with measurements rather than assuming the more sophisticated method always wins.

## References and attribution

- Team B3, Song Jeong-hun and XU JUNYI, *Robot Vacuum Coverage Planning*, Algorithms project, 2026. [Shared implementation and documentation (pinned revision)](https://github.com/seu030102-bit/Algorithm/tree/8d4447131307461964ef2272571221e029871666). Team results in Section 4 are cited from that project; they are not independent measurements.
- Choset, H., and Pignon, P. (1997). *Coverage Path Planning: The Boustrophedon Decomposition*. [Carnegie Mellon Robotics Institute publication](https://publications.ri.cmu.edu/coverage-path-planning-the-boustrophedon-decomposition).
- [LG robot vacuum cleaning modes](https://www.lge.co.kr/support/solutions-20150908207828), as referenced in the team documentation.
- [Roborock: How Does a Robot Vacuum Work?](https://newsroom.roborock.com/gl/news/how-does-a-robot-vacuum-work), as referenced in the team documentation.
- Algorithms DCCS 309, Week 1 course introduction and B3 presentation materials.

The shared project discloses OpenAI Codex assistance with code, comments and tooling. ChatGPT assisted with writing, the supplementary implementation and verification. Codex ran the supplementary benchmark on the student's Windows computer. The full coverage and SLAM figures come from Team B3's published experiments.
