# fast {"max_speed": 1.5, "mpc_max_speed": 1.5, "chase_speed": 1.6, "profile_brake_scale": 0.7, "hold_margin": 0.9}

| group | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| lap0x0 | 1 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 56.5 | 99% | 0.059 | 9.2 | 0 | success 1 |
| lap5x2 | 3 | 67% | 67% | 30% | 1.3 | 0 | 0 | 1 | 138.3 | 99% | 0.088 | 9.9 | 0 | success 2, ball_lost 1 |

| all | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| all | 4 | 75% | 75% | 47% | 1.0 | 0 | 0 | 1 | 111.0 | 99% | 0.081 | 9.7 | 0 | success 3, ball_lost 1 |

| feasible | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| feasible | 4 | 75% | 75% | 47% | 1.0 | 0 | 0 | 1 | 111.0 | 99% | 0.081 | 9.7 | 0 | success 3, ball_lost 1 |
