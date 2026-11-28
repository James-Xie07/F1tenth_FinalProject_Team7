# improved {"max_speed": 2.0, "mpc_max_speed": 2.0, "chase_speed": 2.0, "mpc_max_accel": 1.0, "mpc_max_brake": 1.0, "lat_accel_limit": 3.0, "mpc_lag_comp": true, "chase_lat_accel": 3.0, "ball_roll_decel": 0.2, "kick_mode": false}

| group | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| lap0x0 | 1 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 46.0 | 99% | 0.060 | 17.5 | 0 | success 1 |
| lap5x2 | 3 | 0% | 0% | 2% | 1.0 | 1 | 1 | 1 | — | 23% | 0.097 | 16.9 | 0 | ball_lost 2, vehicle_collision 1 |

| all | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| all | 4 | 25% | 25% | 27% | 0.8 | 1 | 1 | 1 | 46.0 | 42% | 0.088 | 17.0 | 0 | ball_lost 2, success 1, vehicle_collision 1 |

| feasible | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| feasible | 4 | 25% | 25% | 27% | 0.8 | 1 | 1 | 1 | 46.0 | 42% | 0.088 | 17.0 | 0 | ball_lost 2, success 1, vehicle_collision 1 |
