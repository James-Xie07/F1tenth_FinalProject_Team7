# fast {"max_speed": 2.0, "mpc_max_speed": 2.0, "chase_speed": 2.0, "profile_brake_scale": 0.7, "recover_reverse": true}

| group | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| lap0x0 | 1 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 59.2 | 99% | 0.058 | 8.8 | 0 | success 1 |
| lap5x2 | 3 | 0% | 0% | 5% | 3.7 | 0 | 0 | 2 | — | 39% | 0.077 | 8.9 | 0 | ball_lost 3 |

| all | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| all | 4 | 25% | 25% | 28% | 2.8 | 0 | 0 | 2 | 59.2 | 54% | 0.073 | 8.9 | 0 | ball_lost 3, success 1 |

| feasible | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| feasible | 4 | 25% | 25% | 28% | 2.8 | 0 | 0 | 2 | 59.2 | 54% | 0.073 | 8.9 | 0 | ball_lost 3, success 1 |
