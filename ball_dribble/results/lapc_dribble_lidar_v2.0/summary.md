# improved {"max_speed": 2.0, "mpc_max_speed": 2.0, "chase_speed": 2.0, "mpc_max_accel": 1.0, "mpc_max_brake": 1.0, "lat_accel_limit": 3.0, "mpc_lag_comp": true, "chase_lat_accel": 3.0}

| group | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| lap0x0 | 1 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 38.2 | 99% | 0.060 | 13.6 | 0 | success 1 |
| lap5x2 | 3 | 0% | 0% | 3% | 1.3 | 0 | 0 | 1 | — | 28% | 0.073 | 14.2 | 0 | ball_lost 3 |

| all | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| all | 4 | 25% | 25% | 27% | 1.0 | 0 | 0 | 1 | 38.2 | 46% | 0.070 | 14.1 | 0 | ball_lost 3, success 1 |

| feasible | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| feasible | 4 | 25% | 25% | 27% | 1.0 | 0 | 0 | 1 | 38.2 | 46% | 0.070 | 14.1 | 0 | ball_lost 3, success 1 |
