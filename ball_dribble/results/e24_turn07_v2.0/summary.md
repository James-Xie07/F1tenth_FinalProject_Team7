# fast {"max_speed": 2.0, "mpc_max_speed": 2.0, "chase_speed": 2.0, "profile_brake_scale": 0.7, "hold_margin": 0.9, "profile_turn_scale": 0.7}

| group | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| lap0x0 | 1 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 59.8 | 99% | 0.055 | 8.8 | 0 | success 1 |
| lap5x2 | 3 | 67% | 67% | 27% | 3.0 | 0 | 0 | 0 | 147.3 | 94% | 0.097 | 9.0 | 0 | success 2, ball_lost 1 |

| all | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| all | 4 | 75% | 75% | 45% | 2.2 | 0 | 0 | 0 | 118.2 | 95% | 0.086 | 8.9 | 0 | success 3, ball_lost 1 |

| feasible | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| feasible | 4 | 75% | 75% | 45% | 2.2 | 0 | 0 | 0 | 118.2 | 95% | 0.086 | 8.9 | 0 | success 3, ball_lost 1 |
