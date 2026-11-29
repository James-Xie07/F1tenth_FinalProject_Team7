# fast {"max_speed": 1.5, "mpc_max_speed": 1.5, "chase_speed": 1.6, "profile_brake_scale": 0.7, "hold_margin": 0.9}

| group | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| lap0x0 | 1 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 56.5 | 99% | 0.059 | 9.1 | 0 | success 1 |
| lap5x2 | 3 | 67% | 67% | 70% | 0.3 | 1 | 0 | 0 | 54.6 | 94% | 0.067 | 9.4 | 0 | success 2, vehicle_collision 1 |

| all | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| all | 4 | 75% | 75% | 77% | 0.2 | 1 | 0 | 0 | 55.2 | 95% | 0.065 | 9.3 | 0 | success 3, vehicle_collision 1 |

| feasible | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| feasible | 4 | 75% | 75% | 77% | 0.2 | 1 | 0 | 0 | 55.2 | 95% | 0.065 | 9.3 | 0 | success 3, vehicle_collision 1 |
