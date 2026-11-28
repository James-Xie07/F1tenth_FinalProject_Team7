# improved {"max_speed": 1.0, "mpc_max_speed": 1.0, "chase_speed": 1.6, "mpc_max_accel": 1.0, "mpc_max_brake": 1.0, "lat_accel_limit": 3.0, "mpc_lag_comp": true, "chase_lat_accel": 3.0}

| group | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| lap0x0 | 1 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 62.6 | 99% | 0.043 | 14.3 | 0 | success 1 |
| lap5x2 | 3 | 0% | 0% | 8% | 2.7 | 0 | 0 | 1 | — | 55% | 0.047 | 15.3 | 0 | ball_lost 3 |

| all | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| all | 4 | 25% | 25% | 31% | 2.0 | 0 | 0 | 1 | 62.6 | 66% | 0.046 | 15.1 | 0 | ball_lost 3, success 1 |

| feasible | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| feasible | 4 | 25% | 25% | 31% | 2.0 | 0 | 0 | 1 | 62.6 | 66% | 0.046 | 15.1 | 0 | ball_lost 3, success 1 |
