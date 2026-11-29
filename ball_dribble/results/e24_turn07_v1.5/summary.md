# fast {"max_speed": 1.5, "mpc_max_speed": 1.5, "chase_speed": 1.6, "profile_brake_scale": 0.7, "hold_margin": 0.9, "profile_turn_scale": 0.7}

| group | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| lap0x0 | 1 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 61.4 | 99% | 0.054 | 9.4 | 0 | success 1 |
| lap5x2 | 3 | 67% | 67% | 31% | 2.7 | 0 | 0 | 0 | 140.7 | 98% | 0.093 | 9.4 | 0 | success 2, ball_lost 1 |

| all | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| all | 4 | 75% | 75% | 48% | 2.0 | 0 | 0 | 0 | 114.3 | 98% | 0.084 | 9.4 | 0 | success 3, ball_lost 1 |

| feasible | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| feasible | 4 | 75% | 75% | 48% | 2.0 | 0 | 0 | 0 | 114.3 | 98% | 0.084 | 9.4 | 0 | success 3, ball_lost 1 |
