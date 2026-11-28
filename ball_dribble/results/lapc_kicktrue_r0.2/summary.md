# improved {"max_speed": 2.0, "mpc_max_speed": 2.0, "chase_speed": 2.0, "mpc_max_accel": 1.0, "mpc_max_brake": 1.0, "lat_accel_limit": 3.0, "mpc_lag_comp": true, "chase_lat_accel": 3.0, "ball_roll_decel": 0.2, "kick_mode": true}

| group | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| lap0x0 | 1 | 0% | 0% | 3% | 3.0 | 0 | 0 | 0 | — | 44% | 0.055 | 13.3 | 0 | ball_lost 1 |
| lap5x2 | 3 | 0% | 0% | 2% | 2.0 | 1 | 1 | 0 | — | 26% | 0.086 | 14.9 | 0 | ball_lost 2, vehicle_collision 1 |

| all | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| all | 4 | 0% | 0% | 3% | 2.2 | 1 | 1 | 0 | — | 30% | 0.078 | 14.5 | 0 | ball_lost 3, vehicle_collision 1 |

| feasible | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| feasible | 4 | 0% | 0% | 3% | 2.2 | 1 | 1 | 0 | — | 30% | 0.078 | 14.5 | 0 | ball_lost 3, vehicle_collision 1 |
