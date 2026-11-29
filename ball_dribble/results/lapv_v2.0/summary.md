# fast {"max_speed": 2.0, "mpc_max_speed": 2.0, "chase_speed": 2.0, "profile_brake_scale": 0.7}

| group | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| lap0x0 | 1 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 59.2 | 99% | 0.058 | 9.0 | 0 | success 1 |
| lap5x2 | 3 | 0% | 0% | 5% | 4.3 | 0 | 0 | 3 | — | 41% | 0.076 | 9.3 | 0 | ball_lost 2, stalled 1 |

| all | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| all | 4 | 25% | 25% | 29% | 3.2 | 0 | 0 | 3 | 59.2 | 56% | 0.072 | 9.2 | 0 | ball_lost 2, success 1, stalled 1 |

| feasible | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| feasible | 4 | 25% | 25% | 29% | 3.2 | 0 | 0 | 3 | 59.2 | 56% | 0.072 | 9.2 | 0 | ball_lost 2, success 1, stalled 1 |
