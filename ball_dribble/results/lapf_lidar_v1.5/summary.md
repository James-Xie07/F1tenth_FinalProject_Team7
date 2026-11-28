# fast {"max_speed": 1.5, "mpc_max_speed": 1.5, "chase_speed": 1.6, "avoid_margin": 0.02, "mpc_obs_margin": 0.01}

| group | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| lap0x0 | 1 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 44.7 | 99% | 0.054 | 15.5 | 0 | success 1 |
| lap5x2 | 3 | 33% | 33% | 64% | 6.3 | 0 | 0 | 1 | 44.8 | 67% | 0.039 | 14.3 | 0 | success 1, stalled 1, ball_lost 1 |

| all | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| all | 4 | 50% | 50% | 73% | 4.8 | 0 | 0 | 1 | 44.8 | 75% | 0.042 | 14.6 | 0 | success 2, stalled 1, ball_lost 1 |

| feasible | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| feasible | 4 | 50% | 50% | 73% | 4.8 | 0 | 0 | 1 | 44.8 | 75% | 0.042 | 14.6 | 0 | success 2, stalled 1, ball_lost 1 |
