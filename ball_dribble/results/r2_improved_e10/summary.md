# improved {}

| group | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| approach_angle | 5 | 100% | 100% | 88% | 0.2 | 0 | 0 | 0 | 28.9 | 97% | 0.076 | 11.4 | 0 | success 5 |
| between | 5 | 100% | 100% | 77% | 0.4 | 0 | 0 | 0 | 30.9 | 97% | 0.031 | 12.3 | 0 | success 5 |
| blocked | 5 | 0% | 0% | 81% | 1.2 | 0 | 0 | 0 | — | 36% | 0.020 | 10.3 | 0 | blocked_stop 4, ball_lost 1 |
| direct | 5 | 80% | 80% | 98% | 0.8 | 0 | 0 | 0 | 29.6 | 81% | 0.197 | 11.8 | 0 | success 4, stalled 1 |
| dynamic | 5 | 100% | 100% | 96% | 1.0 | 0 | 0 | 0 | 31.1 | 98% | 0.065 | 11.1 | 0 | success 5 |
| level0 | 10 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 29.2 | 97% | 0.031 | 12.9 | 0 | success 10 |
| level1 | 10 | 100% | 100% | 98% | 0.4 | 0 | 0 | 0 | 29.6 | 97% | 0.049 | 12.1 | 0 | success 10 |
| level2 | 10 | 90% | 90% | 98% | 0.7 | 0 | 0 | 0 | 30.6 | 89% | 0.128 | 17.2 | 0 | success 9, stalled 1 |
| level3 | 10 | 100% | 100% | 96% | 1.4 | 0 | 0 | 0 | 31.0 | 98% | 0.033 | 12.9 | 0 | success 10 |
| level4 | 10 | 70% | 70% | 82% | 1.2 | 0 | 0 | 0 | 32.8 | 83% | 0.214 | 15.0 | 0 | success 7, stalled 3 |
| level5 | 10 | 40% | 40% | 64% | 5.0 | 51 | 0 | 3 | 56.2 | 77% | 0.348 | 11.9 | 0 | vehicle_collision 6, success 4 |
| narrow | 5 | 100% | 100% | 96% | 1.4 | 0 | 0 | 0 | 31.3 | 98% | 0.041 | 11.5 | 0 | success 5 |
| near_ball | 5 | 80% | 80% | 99% | 0.2 | 0 | 0 | 0 | 29.2 | 78% | 0.131 | 14.7 | 0 | success 4, stalled 1 |
| near_target | 5 | 40% | 40% | 99% | 0.4 | 0 | 0 | 0 | 32.7 | 57% | 0.139 | 10.8 | 0 | stalled 3, success 2 |
| near_vehicle | 5 | 100% | 100% | 98% | 0.4 | 0 | 0 | 0 | 30.0 | 98% | 0.057 | 15.8 | 0 | success 5 |
| separation | 5 | 80% | 80% | 64% | 2.4 | 0 | 0 | 1 | 34.5 | 85% | 0.061 | 11.1 | 0 | success 4, ball_lost 1 |
| sudden | 5 | 80% | 80% | 98% | 0.8 | 0 | 0 | 0 | 29.9 | 81% | 0.207 | 10.9 | 0 | success 4, stalled 1 |

| all | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| all | 115 | 81% | 81% | 90% | 1.2 | 51 | 0 | 4 | 31.7 | 87% | 0.114 | 12.9 | 0 | success 93, stalled 10, vehicle_collision 6, blocked_stop 4, ball_lost 2 |

| feasible | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| feasible | 110 | 85% | 85% | 90% | 1.2 | 51 | 0 | 4 | 31.7 | 89% | 0.119 | 13.0 | 0 | success 93, stalled 10, vehicle_collision 6, ball_lost 1 |
