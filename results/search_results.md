# Search comparison results

Environment: Windows-11-10.0.26200-SP0; Python 3.13.16. Five runs per case; median wall time.

| Map | Size | Algorithm | Steps | Quarter-turns | Estimated seconds | Expanded states | Median ms |
|---|---:|---|---:|---:|---:|---:|---:|
| open | 12 | BFS | 18 | 1 | 11.8 | 140 | 0.2029 |
| open | 12 | Dijkstra | 18 | 1 | 11.8 | 490 | 1.8984 |
| open | 12 | A* | 18 | 1 | 11.8 | 60 | 0.3059 |
| open | 24 | BFS | 42 | 1 | 26.2 | 572 | 0.8478 |
| open | 24 | Dijkstra | 42 | 1 | 26.2 | 2170 | 9.283 |
| open | 24 | A* | 42 | 1 | 26.2 | 924 | 4.7706 |
| open | 48 | BFS | 90 | 1 | 55.0 | 2300 | 3.4731 |
| open | 48 | Dijkstra | 90 | 1 | 55.0 | 8986 | 39.4626 |
| open | 48 | A* | 90 | 1 | 55.0 | 4140 | 23.8756 |
| alternating_walls | 12 | BFS | 18 | 2 | 12.8 | 74 | 0.1055 |
| alternating_walls | 12 | Dijkstra | 18 | 1 | 11.8 | 179 | 0.6362 |
| alternating_walls | 12 | A* | 18 | 1 | 11.8 | 25 | 0.1211 |
| alternating_walls | 24 | BFS | 84 | 6 | 56.4 | 364 | 0.5157 |
| alternating_walls | 24 | Dijkstra | 84 | 5 | 55.4 | 1199 | 4.1592 |
| alternating_walls | 24 | A* | 84 | 5 | 55.4 | 948 | 3.4818 |
| alternating_walls | 48 | BFS | 360 | 14 | 230.0 | 1664 | 2.5361 |
| alternating_walls | 48 | Dijkstra | 360 | 13 | 229.0 | 5831 | 21.3093 |
| alternating_walls | 48 | A* | 360 | 13 | 229.0 | 5185 | 19.9611 |

Small exhaustive check: 12 simple paths on the open 3×3 grid; best cost 3.40 s. A* matches.

All six Dijkstra/A* cost comparisons agree. A* never exceeds the BFS route cost under the common time model. BFS counts position expansions; weighted searches count position-heading expansions, so those counts are not directly equivalent.
