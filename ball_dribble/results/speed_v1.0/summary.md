# improved {"max_speed": 1.0, "mpc_max_speed": 1.0, "mpc_max_accel": 1.0, "mpc_max_brake": 1.0, "lat_accel_limit": 3.0}

| group | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| approach_angle | 1 | 100% | 100% | 83% | 0.0 | 0 | 0 | 0 | 19.6 | 98% | 0.090 | 11.8 | 0 | success 1 |
| between | 1 | 100% | 100% | 63% | 0.0 | 0 | 0 | 0 | 17.9 | 97% | 0.030 | 12.0 | 0 | success 1 |
| level0 | 1 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 14.3 | 97% | 0.031 | 11.7 | 0 | success 1 |
| level1 | 1 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 14.3 | 97% | 0.058 | 11.8 | 0 | success 1 |
| level2 | 2 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 15.1 | 98% | 0.030 | 12.4 | 0 | success 2 |
| level3 | 2 | 100% | 100% | 94% | 0.5 | 0 | 0 | 0 | 15.6 | 98% | 0.029 | 12.3 | 0 | success 2 |
| level4 | 2 | 50% | 50% | 55% | 0.5 | 0 | 0 | 0 | 14.2 | 61% | 0.167 | 12.2 | 0 | success 1, ball_lost 1 |
| narrow | 1 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 14.4 | 98% | 0.016 | 12.8 | 0 | success 1 |
| near_target | 1 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 14.5 | 97% | 0.031 | 12.0 | 0 | success 1 |

| all | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| all | 12 | 92% | 92% | 87% | 0.2 | 0 | 0 | 0 | 15.5 | 92% | 0.059 | 12.1 | 0 | success 11, ball_lost 1 |

| feasible | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| feasible | 12 | 92% | 92% | 87% | 0.2 | 0 | 0 | 0 | 15.5 | 92% | 0.059 | 12.1 | 0 | success 11, ball_lost 1 |
