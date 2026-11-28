# improved {"max_speed": 0.5, "mpc_max_speed": 0.5, "mpc_max_accel": 1.0, "mpc_max_brake": 1.0, "lat_accel_limit": 3.0}

| group | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| level3 | 2 | 0% | 0% | 46% | 1.0 | 0 | 0 | 0 | — | 25% | 0.427 | 14.1 | 0 | blocked_stop 1, ball_lost 1 |
| narrow | 1 | 0% | 0% | 97% | 1.0 | 0 | 0 | 0 | — | 21% | 0.008 | 13.3 | 0 | blocked_stop 1 |
| near_target | 1 | 0% | 0% | 31% | 1.0 | 0 | 0 | 0 | — | 91% | 0.028 | 13.4 | 0 | blocked_stop 1 |

| all | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| all | 4 | 0% | 0% | 55% | 1.0 | 0 | 0 | 0 | — | 40% | 0.222 | 13.7 | 0 | blocked_stop 3, ball_lost 1 |

| feasible | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| feasible | 4 | 0% | 0% | 55% | 1.0 | 0 | 0 | 0 | — | 40% | 0.222 | 13.7 | 0 | blocked_stop 3, ball_lost 1 |
