# improved {"max_speed": 0.5, "mpc_max_speed": 0.5, "mpc_max_accel": 1.0, "mpc_max_brake": 1.0, "lat_accel_limit": 3.0}

| group | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| approach_angle | 1 | 100% | 100% | 91% | 0.0 | 0 | 0 | 0 | 34.2 | 98% | 0.079 | 17.4 | 0 | success 1 |
| between | 1 | 100% | 100% | 68% | 0.0 | 0 | 0 | 0 | 31.9 | 97% | 0.025 | 17.8 | 0 | success 1 |
| level0 | 1 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 25.4 | 97% | 0.027 | 13.7 | 0 | success 1 |
| level1 | 1 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 25.3 | 97% | 0.032 | 13.5 | 0 | success 1 |
| level2 | 2 | 100% | 100% | 98% | 1.0 | 0 | 0 | 0 | 29.9 | 98% | 0.103 | 13.2 | 0 | success 2 |
| level3 | 2 | 0% | 0% | 39% | 1.0 | 0 | 0 | 0 | — | 24% | 0.431 | 15.2 | 0 | blocked_stop 1, ball_lost 1 |
| level4 | 2 | 100% | 100% | 79% | 3.5 | 0 | 0 | 0 | 41.0 | 97% | 0.285 | 17.6 | 0 | success 2 |
| narrow | 1 | 0% | 0% | 98% | 1.0 | 0 | 0 | 0 | — | 21% | 0.010 | 15.8 | 0 | blocked_stop 1 |
| near_target | 1 | 0% | 0% | 31% | 1.0 | 0 | 0 | 0 | — | 91% | 0.028 | 15.0 | 0 | blocked_stop 1 |

| all | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| all | 12 | 67% | 67% | 77% | 1.1 | 0 | 0 | 0 | 32.3 | 78% | 0.153 | 15.4 | 0 | success 8, blocked_stop 3, ball_lost 1 |

| feasible | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| feasible | 12 | 67% | 67% | 77% | 1.1 | 0 | 0 | 0 | 32.3 | 78% | 0.153 | 15.4 | 0 | success 8, blocked_stop 3, ball_lost 1 |
