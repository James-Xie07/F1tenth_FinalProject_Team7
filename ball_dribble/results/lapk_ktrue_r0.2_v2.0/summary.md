# fast {"max_speed": 2.0, "mpc_max_speed": 2.0, "chase_speed": 2.0, "ball_roll_decel": 0.2, "kick_mode": true}

| group | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| lap0x0 | 1 | 100% | 100% | 86% | 3.0 | 0 | 0 | 0 | 48.1 | 99% | 0.076 | 13.1 | 0 | success 1 |
| lap5x2 | 3 | 33% | 33% | 15% | 2.0 | 0 | 0 | 1 | 129.2 | 71% | 0.050 | 13.7 | 0 | ball_lost 2, success 1 |

| all | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| all | 4 | 50% | 50% | 32% | 2.2 | 0 | 0 | 1 | 88.7 | 78% | 0.056 | 13.5 | 0 | success 2, ball_lost 2 |

| feasible | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| feasible | 4 | 50% | 50% | 32% | 2.2 | 0 | 0 | 1 | 88.7 | 78% | 0.056 | 13.5 | 0 | success 2, ball_lost 2 |
