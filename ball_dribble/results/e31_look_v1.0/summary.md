# lap {"max_speed": 1.0, "mpc_max_speed": 1.0, "chase_speed": 1.1, "recover_reverse": true, "track_walls": true, "unseen_roll_max": 0.5, "recover_look": true}

| group | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| lap0x0 | 1 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 65.0 | 99% | 0.052 | 9.6 | 0 | success 1 |
| lap5x2 | 6 | 50% | 50% | 62% | 1.2 | 0 | 0 | 0 | 65.7 | 71% | 0.123 | 10.6 | 0 | success 3, ball_lost 2, stalled 1 |

| all | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| all | 7 | 57% | 57% | 68% | 1.0 | 0 | 0 | 0 | 65.5 | 75% | 0.113 | 10.4 | 0 | success 4, ball_lost 2, stalled 1 |

| feasible | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| feasible | 7 | 57% | 57% | 68% | 1.0 | 0 | 0 | 0 | 65.5 | 75% | 0.113 | 10.4 | 0 | success 4, ball_lost 2, stalled 1 |
