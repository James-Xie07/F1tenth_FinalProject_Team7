# lap {"max_speed": 0.8, "mpc_max_speed": 0.8, "chase_speed": 0.9, "profile_brake_scale": 1.0, "hold_margin": 1.0}

| group | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| lap0x0 | 1 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 78.1 | 99% | 0.046 | 10.9 | 0 | success 1 |
| lap5x2 | 10 | 90% | 90% | 85% | 1.0 | 0 | 0 | 0 | 96.8 | 98% | 0.105 | 11.9 | 0 | success 9, ball_lost 1 |

| all | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| all | 11 | 91% | 91% | 86% | 0.9 | 0 | 0 | 0 | 95.0 | 98% | 0.100 | 11.8 | 0 | success 10, ball_lost 1 |

| feasible | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| feasible | 11 | 91% | 91% | 86% | 0.9 | 0 | 0 | 0 | 95.0 | 98% | 0.100 | 11.8 | 0 | success 10, ball_lost 1 |
