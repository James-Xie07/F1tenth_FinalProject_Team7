# improved {"max_speed": 2.0, "mpc_max_speed": 2.0, "chase_speed": 2.0, "mpc_max_accel": 1.0, "mpc_max_brake": 1.0, "lat_accel_limit": 3.0, "mpc_lag_comp": true, "chase_lat_accel": 3.0, "ball_roll_decel": 0.35, "kick_mode": false}

| group | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| lap0x0 | 1 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 38.2 | 99% | 0.060 | 13.8 | 0 | success 1 |
| lap5x2 | 3 | 0% | 0% | 3% | 1.3 | 1 | 0 | 2 | — | 34% | 0.045 | 15.8 | 0 | ball_lost 2, vehicle_collision 1 |

| all | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| all | 4 | 25% | 25% | 27% | 1.0 | 1 | 0 | 2 | 38.2 | 50% | 0.049 | 15.3 | 0 | ball_lost 2, success 1, vehicle_collision 1 |

| feasible | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| feasible | 4 | 25% | 25% | 27% | 1.0 | 1 | 0 | 2 | 38.2 | 50% | 0.049 | 15.3 | 0 | ball_lost 2, success 1, vehicle_collision 1 |
