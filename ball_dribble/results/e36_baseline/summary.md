# baseline {"max_speed": 0.8, "mpc_max_speed": 0.8, "chase_speed": 0.9}

| group | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| lap0x0 | 1 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 124.2 | 99% | 0.025 | 11.6 | 0 | success 1 |
| lap5x2 | 10 | 0% | 0% | 17% | 1.9 | 171 | 0 | 29 | — | 25% | 0.305 | 11.1 | 0 | vehicle_collision 10 |

| all | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| all | 11 | 9% | 9% | 24% | 1.7 | 171 | 0 | 29 | 124.2 | 32% | 0.280 | 11.1 | 0 | vehicle_collision 10, success 1 |

| feasible | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| feasible | 11 | 9% | 9% | 24% | 1.7 | 171 | 0 | 29 | 124.2 | 32% | 0.280 | 11.1 | 0 | vehicle_collision 10, success 1 |
