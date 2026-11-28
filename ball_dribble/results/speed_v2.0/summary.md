# improved {"max_speed": 2.0, "mpc_max_speed": 2.0, "mpc_max_accel": 1.0, "mpc_max_brake": 1.0, "lat_accel_limit": 3.0}

| group | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| approach_angle | 1 | 100% | 100% | 67% | 1.0 | 0 | 0 | 0 | 15.0 | 98% | 0.032 | 12.3 | 0 | success 1 |
| between | 1 | 100% | 100% | 58% | 0.0 | 0 | 0 | 0 | 15.0 | 99% | 0.059 | 11.5 | 0 | success 1 |
| level0 | 1 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 10.9 | 97% | 0.022 | 11.2 | 0 | success 1 |
| level1 | 1 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 10.9 | 97% | 0.034 | 11.9 | 0 | success 1 |
| level2 | 2 | 50% | 50% | 55% | 0.5 | 0 | 0 | 0 | 11.0 | 81% | 0.024 | 12.4 | 0 | success 1, ball_lost 1 |
| level3 | 2 | 100% | 100% | 85% | 1.0 | 0 | 0 | 0 | 12.5 | 98% | 0.028 | 12.6 | 0 | success 2 |
| level4 | 2 | 50% | 50% | 55% | 1.0 | 0 | 0 | 0 | 10.9 | 62% | 0.225 | 12.7 | 0 | success 1, ball_lost 1 |
| narrow | 1 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 11.0 | 99% | 0.022 | 12.5 | 0 | success 1 |
| near_target | 1 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 10.9 | 97% | 0.023 | 11.6 | 0 | success 1 |

| all | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| all | 12 | 83% | 83% | 76% | 0.5 | 0 | 0 | 0 | 12.1 | 89% | 0.062 | 12.2 | 0 | success 10, ball_lost 2 |

| feasible | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| feasible | 12 | 83% | 83% | 76% | 0.5 | 0 | 0 | 0 | 12.1 | 89% | 0.062 | 12.2 | 0 | success 10, ball_lost 2 |
