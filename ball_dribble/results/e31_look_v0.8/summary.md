# lap {"max_speed": 0.8, "mpc_max_speed": 0.8, "chase_speed": 0.9, "recover_reverse": true, "track_walls": true, "unseen_roll_max": 0.5, "recover_look": true}

| group | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| lap0x0 | 1 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 78.1 | 99% | 0.046 | 10.5 | 0 | success 1 |
| lap5x2 | 6 | 83% | 83% | 86% | 1.2 | 0 | 0 | 0 | 87.4 | 99% | 0.099 | 11.1 | 0 | success 5, ball_lost 1 |

| all | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| all | 7 | 86% | 86% | 88% | 1.0 | 0 | 0 | 0 | 85.8 | 99% | 0.092 | 11.0 | 0 | success 6, ball_lost 1 |

| feasible | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| feasible | 7 | 86% | 86% | 88% | 1.0 | 0 | 0 | 0 | 85.8 | 99% | 0.092 | 11.0 | 0 | success 6, ball_lost 1 |
