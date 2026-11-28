# improved {}

| group | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| approach_angle | 5 | 100% | 100% | 88% | 0.2 | 0 | 0 | 0 | 29.0 | 97% | 0.076 | 11.2 | 0 | success 5 |
| between | 5 | 100% | 100% | 74% | 0.6 | 0 | 0 | 0 | 32.1 | 97% | 0.031 | 17.4 | 0 | success 5 |
| blocked | 5 | 0% | 0% | 81% | 1.2 | 0 | 0 | 0 | — | 36% | 0.020 | 9.8 | 0 | blocked_stop 4, ball_lost 1 |
| direct | 5 | 80% | 80% | 81% | 1.0 | 0 | 0 | 0 | 29.6 | 80% | 0.136 | 12.7 | 0 | success 4, ball_lost 1 |
| dynamic | 5 | 100% | 100% | 95% | 1.0 | 0 | 0 | 0 | 31.6 | 98% | 0.065 | 10.3 | 0 | success 5 |
| level0 | 10 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 29.2 | 97% | 0.031 | 12.6 | 0 | success 10 |
| level1 | 10 | 100% | 100% | 98% | 0.4 | 0 | 0 | 0 | 29.6 | 97% | 0.049 | 12.7 | 0 | success 10 |
| level2 | 10 | 90% | 90% | 89% | 0.8 | 0 | 0 | 0 | 30.6 | 89% | 0.097 | 13.9 | 0 | success 9, ball_lost 1 |
| level3 | 10 | 100% | 100% | 96% | 1.4 | 0 | 0 | 0 | 31.0 | 98% | 0.033 | 14.4 | 0 | success 10 |
| level4 | 10 | 80% | 80% | 82% | 1.7 | 0 | 0 | 0 | 33.4 | 88% | 0.177 | 12.3 | 0 | success 8, stalled 1, ball_lost 1 |
| level5 | 10 | 20% | 40% | 69% | 4.7 | 45 | 0 | 3 | 56.3 | 79% | 0.361 | 12.9 | 0 | vehicle_collision 8, success 2 |
| narrow | 5 | 100% | 100% | 96% | 1.4 | 0 | 0 | 0 | 31.3 | 98% | 0.041 | 12.0 | 0 | success 5 |
| near_ball | 5 | 100% | 100% | 96% | 0.8 | 0 | 0 | 0 | 34.2 | 98% | 0.122 | 12.0 | 0 | success 5 |
| near_target | 5 | 40% | 40% | 77% | 1.4 | 0 | 0 | 0 | 32.7 | 57% | 0.120 | 11.0 | 0 | success 2, stalled 2, ball_lost 1 |
| near_vehicle | 5 | 100% | 100% | 98% | 0.4 | 0 | 0 | 0 | 30.0 | 98% | 0.057 | 12.8 | 0 | success 5 |
| separation | 5 | 60% | 60% | 50% | 1.8 | 0 | 0 | 1 | 32.5 | 69% | 0.104 | 10.6 | 0 | success 3, ball_lost 2 |
| sudden | 5 | 80% | 80% | 81% | 1.0 | 0 | 0 | 0 | 29.9 | 80% | 0.192 | 10.8 | 0 | success 4, ball_lost 1 |

| all | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| all | 115 | 80% | 82% | 86% | 1.3 | 45 | 0 | 4 | 32.0 | 87% | 0.107 | 12.5 | 0 | success 92, ball_lost 8, vehicle_collision 8, blocked_stop 4, stalled 3 |

| feasible | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| feasible | 110 | 84% | 85% | 87% | 1.3 | 45 | 0 | 4 | 32.0 | 89% | 0.111 | 12.6 | 0 | success 92, vehicle_collision 8, ball_lost 7, stalled 3 |
