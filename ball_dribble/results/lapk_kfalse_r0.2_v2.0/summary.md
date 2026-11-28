# fast {"max_speed": 2.0, "mpc_max_speed": 2.0, "chase_speed": 2.0, "ball_roll_decel": 0.2, "kick_mode": false}

| group | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| lap0x0 | 1 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 46.7 | 99% | 0.064 | 12.7 | 0 | success 1 |
| lap5x2 | 3 | 33% | 33% | 14% | 2.0 | 0 | 0 | 1 | 129.2 | 62% | 0.079 | 13.8 | 0 | ball_lost 2, success 1 |

| all | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| all | 4 | 50% | 50% | 35% | 1.5 | 0 | 0 | 1 | 87.9 | 71% | 0.076 | 13.6 | 0 | success 2, ball_lost 2 |

| feasible | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| feasible | 4 | 50% | 50% | 35% | 1.5 | 0 | 0 | 1 | 87.9 | 71% | 0.076 | 13.6 | 0 | success 2, ball_lost 2 |
