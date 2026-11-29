# fast {"max_speed": 2.0, "mpc_max_speed": 2.0, "chase_speed": 2.0, "hold_margin": 0.9, "recover_reverse": true, "track_walls": true}

| group | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| level0 | 5 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 14.8 | 98% | 0.065 | 10.3 | 0 | success 5 |
| level1 | 5 | 80% | 80% | 80% | 0.6 | 1 | 0 | 2 | 13.2 | 94% | 0.087 | 11.1 | 0 | success 4, vehicle_collision 1 |

| all | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| all | 10 | 90% | 90% | 90% | 0.3 | 1 | 0 | 2 | 14.1 | 96% | 0.076 | 10.7 | 0 | success 9, vehicle_collision 1 |

| feasible | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| feasible | 10 | 90% | 90% | 90% | 0.3 | 1 | 0 | 2 | 14.1 | 96% | 0.076 | 10.7 | 0 | success 9, vehicle_collision 1 |
