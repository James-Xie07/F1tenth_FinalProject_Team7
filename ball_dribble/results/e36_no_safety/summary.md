# lap {"max_speed": 0.8, "mpc_max_speed": 0.8, "chase_speed": 0.9, "ablate_safety_filter": true}

| group | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| lap0x0 | 1 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 78.1 | 99% | 0.046 | 10.8 | 0 | success 1 |
| lap5x2 | 10 | 80% | 100% | 99% | 0.4 | 1 | 2 | 0 | 88.1 | 100% | 0.100 | 10.9 | 0 | success 8, vehicle_collision 2 |

| all | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| all | 11 | 82% | 100% | 99% | 0.4 | 1 | 2 | 0 | 87.2 | 100% | 0.096 | 10.9 | 0 | success 9, vehicle_collision 2 |

| feasible | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| feasible | 11 | 82% | 100% | 99% | 0.4 | 1 | 2 | 0 | 87.2 | 100% | 0.096 | 10.9 | 0 | success 9, vehicle_collision 2 |
