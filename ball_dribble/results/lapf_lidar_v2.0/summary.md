# fast {"max_speed": 2.0, "mpc_max_speed": 2.0, "chase_speed": 2.0, "avoid_margin": 0.02, "mpc_obs_margin": 0.01}

| group | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| lap0x0 | 1 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 39.5 | 99% | 0.059 | 14.6 | 0 | success 1 |
| lap5x2 | 3 | 67% | 67% | 37% | 4.0 | 0 | 0 | 0 | 225.2 | 67% | 0.060 | 14.0 | 0 | success 2, ball_lost 1 |

| all | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| all | 4 | 75% | 75% | 53% | 3.0 | 0 | 0 | 0 | 163.3 | 75% | 0.060 | 14.1 | 0 | success 3, ball_lost 1 |

| feasible | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| feasible | 4 | 75% | 75% | 53% | 3.0 | 0 | 0 | 0 | 163.3 | 75% | 0.060 | 14.1 | 0 | success 3, ball_lost 1 |
