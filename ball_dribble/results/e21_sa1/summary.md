# improved {"safety_speed_aware": true}

| group | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| direct | 1 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 26.4 | 97% | 0.030 | 10.2 | 0 | success 1 |
| level1 | 1 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 26.4 | 97% | 0.066 | 14.7 | 0 | success 1 |
| level2 | 1 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 26.4 | 97% | 0.030 | 15.7 | 0 | success 1 |
| level3 | 2 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 28.4 | 98% | 0.050 | 15.4 | 0 | success 2 |
| level4 | 2 | 50% | 50% | 55% | 0.5 | 1 | 0 | 0 | 26.3 | 62% | 0.231 | 15.0 | 0 | success 1, vehicle_collision 1 |
| narrow | 1 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 30.1 | 98% | 0.073 | 14.7 | 0 | success 1 |

| all | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| all | 8 | 88% | 88% | 89% | 0.1 | 1 | 0 | 0 | 27.5 | 89% | 0.095 | 14.5 | 0 | success 7, vehicle_collision 1 |

| feasible | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| feasible | 8 | 88% | 88% | 89% | 0.1 | 1 | 0 | 0 | 27.5 | 89% | 0.095 | 14.5 | 0 | success 7, vehicle_collision 1 |
