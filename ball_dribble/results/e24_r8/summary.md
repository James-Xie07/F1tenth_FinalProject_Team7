# fast {"max_speed": 1.5, "mpc_max_speed": 1.5, "chase_speed": 1.6, "profile_brake_scale": 0.7}

| group | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| lap0x0 | 1 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 60.0 | 99% | 0.060 | 9.1 | 0 | success 1 |
| lap5x2 | 3 | 67% | 67% | 48% | 2.0 | 0 | 0 | 0 | 97.6 | 94% | 0.097 | 9.3 | 0 | success 2, ball_lost 1 |

| all | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| all | 4 | 75% | 75% | 61% | 1.5 | 0 | 0 | 0 | 85.0 | 95% | 0.088 | 9.3 | 0 | success 3, ball_lost 1 |

| feasible | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| feasible | 4 | 75% | 75% | 61% | 1.5 | 0 | 0 | 0 | 85.0 | 95% | 0.088 | 9.3 | 0 | success 3, ball_lost 1 |
