# improved {}

| group | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| between | 3 | 100% | 100% | 78% | 0.3 | 0 | 0 | 0 | 29.8 | 97% | 0.025 | 12.5 | 0 | success 3 |
| dynamic | 3 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 29.2 | 98% | 0.064 | 12.6 | 0 | success 3 |
| level2 | 5 | 80% | 80% | 97% | 0.6 | 0 | 0 | 0 | 29.3 | 81% | 0.202 | 10.6 | 0 | success 4, stalled 1 |
| level3 | 5 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 29.6 | 98% | 0.038 | 10.7 | 0 | success 5 |
| level4 | 5 | 80% | 80% | 99% | 0.6 | 0 | 0 | 0 | 28.5 | 85% | 0.190 | 11.6 | 0 | success 4, stalled 1 |
| level5 | 5 | 20% | 60% | 71% | 3.0 | 5 | 0 | 0 | 43.9 | 77% | 0.118 | 12.5 | 0 | vehicle_collision 3, stalled 1, success 1 |
| narrow | 3 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 29.1 | 98% | 0.028 | 12.8 | 0 | success 3 |
| near_ball | 3 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 29.2 | 98% | 0.074 | 12.6 | 0 | success 3 |
| near_target | 3 | 67% | 67% | 100% | 0.0 | 0 | 0 | 0 | 28.7 | 32% | 0.041 | 12.3 | 0 | success 2, stalled 1 |
| separation | 3 | 100% | 100% | 79% | 2.0 | 0 | 0 | 1 | 31.8 | 97% | 0.093 | 12.1 | 0 | success 3 |
| sudden | 3 | 67% | 67% | 99% | 0.3 | 0 | 0 | 0 | 28.2 | 69% | 0.305 | 12.5 | 0 | success 2, stalled 1 |

| all | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| all | 41 | 80% | 85% | 93% | 0.7 | 5 | 0 | 1 | 30.6 | 85% | 0.113 | 11.9 | 0 | success 33, stalled 5, vehicle_collision 3 |

| feasible | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| feasible | 41 | 80% | 85% | 93% | 0.7 | 5 | 0 | 1 | 30.6 | 85% | 0.113 | 11.9 | 0 | success 33, stalled 5, vehicle_collision 3 |
