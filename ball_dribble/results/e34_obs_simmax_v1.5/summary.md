# simmax {"max_speed": 1.5, "mpc_max_speed": 1.5}

| group | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| lap4x2d4 | 8 | 88% | 100% | 100% | 0.1 | 1 | 0 | 0 | 266.3 | 100% | 0.045 | 10.9 | 0 | success 7, vehicle_collision 1 |
| lap6x2 | 8 | 75% | 88% | 100% | 0.1 | 1 | 0 | 0 | 269.6 | 94% | 0.050 | 11.8 | 0 | success 6, stalled 1, vehicle_collision 1 |

| all | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| all | 16 | 81% | 94% | 100% | 0.1 | 2 | 0 | 0 | 267.9 | 97% | 0.047 | 11.3 | 0 | success 13, vehicle_collision 2, stalled 1 |

| feasible | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| feasible | 16 | 81% | 94% | 100% | 0.1 | 2 | 0 | 0 | 267.9 | 97% | 0.047 | 11.3 | 0 | success 13, vehicle_collision 2, stalled 1 |
