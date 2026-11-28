# improved {"max_speed": 0.5, "mpc_max_speed": 0.5, "mpc_max_accel": 1.0, "mpc_max_brake": 1.0, "lat_accel_limit": 3.0}

| group | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| approach_angle | 1 | 100% | 100% | 90% | 0.0 | 0 | 0 | 0 | 34.4 | 98% | 0.077 | 19.6 | 0 | success 1 |
| between | 1 | 100% | 100% | 76% | 0.0 | 0 | 0 | 0 | 28.4 | 97% | 0.021 | 15.2 | 0 | success 1 |
| level0 | 1 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 25.4 | 97% | 0.027 | 9.9 | 0 | success 1 |
| level1 | 1 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 25.4 | 97% | 0.060 | 11.3 | 0 | success 1 |
| level2 | 2 | 100% | 100% | 98% | 0.5 | 0 | 0 | 0 | 27.0 | 97% | 0.022 | 13.5 | 0 | success 2 |
| level3 | 2 | 100% | 100% | 98% | 0.5 | 0 | 0 | 0 | 27.5 | 98% | 0.027 | 13.0 | 0 | success 2 |
| level4 | 2 | 100% | 100% | 98% | 1.0 | 0 | 0 | 0 | 28.1 | 97% | 0.080 | 13.0 | 0 | success 2 |
| narrow | 1 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 25.5 | 98% | 0.012 | 14.2 | 0 | success 1 |
| near_target | 1 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 25.9 | 97% | 0.027 | 13.2 | 0 | success 1 |

| all | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| all | 12 | 100% | 100% | 96% | 0.3 | 0 | 0 | 0 | 27.5 | 97% | 0.040 | 13.5 | 0 | success 12 |

| feasible | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| feasible | 12 | 100% | 100% | 96% | 0.3 | 0 | 0 | 0 | 27.5 | 97% | 0.040 | 13.5 | 0 | success 12 |
