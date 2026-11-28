# baseline {}

| group | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| approach_angle | 1 | 0% | 0% | 0% | 0.0 | 0 | 0 | 0 | — | 0% | 0.411 | 18.1 | 0 | ball_lost 1 |
| between | 1 | 0% | 0% | 0% | 0.0 | 0 | 0 | 0 | — | 0% | — | — | 0 | ball_lost 1 |
| direct | 1 | 0% | 0% | 21% | 1.0 | 3 | 0 | 2 | — | 52% | 0.123 | 18.9 | 0 | vehicle_collision 1 |
| level0 | 4 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 29.6 | 97% | 0.022 | 17.9 | 0 | success 4 |
| level1 | 4 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 29.6 | 97% | 0.022 | 17.7 | 0 | success 4 |
| level2 | 4 | 0% | 0% | 23% | 1.5 | 15 | 0 | 4 | — | 61% | 0.044 | 16.1 | 0 | vehicle_collision 4 |
| level3 | 4 | 0% | 100% | 100% | 0.0 | 7 | 0 | 1 | 29.6 | 97% | 0.023 | 14.5 | 0 | vehicle_collision 4 |
| level4 | 4 | 0% | 0% | 9% | 2.0 | 24 | 0 | 8 | — | 16% | 0.051 | 15.3 | 0 | vehicle_collision 4 |
| narrow | 1 | 0% | 0% | 32% | 1.0 | 2 | 0 | 1 | — | 86% | 0.030 | 19.2 | 0 | vehicle_collision 1 |
| near_ball | 1 | 0% | 100% | 100% | 0.0 | 1 | 0 | 0 | 27.6 | 97% | 0.028 | 22.1 | 0 | vehicle_collision 1 |
| near_target | 1 | 0% | 0% | 35% | 1.0 | 2 | 0 | 1 | — | 93% | 0.010 | 19.1 | 0 | vehicle_collision 1 |
| near_vehicle | 1 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 27.6 | 97% | 0.029 | 22.2 | 0 | success 1 |
| separation | 1 | 0% | 0% | 11% | 1.0 | 3 | 0 | 0 | — | 39% | 0.026 | 11.3 | 0 | vehicle_collision 1 |
| sudden | 1 | 0% | 0% | 21% | 1.0 | 3 | 0 | 2 | — | 52% | 0.123 | 12.5 | 0 | vehicle_collision 1 |

| all | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| all | 29 | 31% | 48% | 57% | 0.7 | 60 | 0 | 19 | 29.3 | 69% | 0.051 | 16.8 | 0 | vehicle_collision 18, success 9, ball_lost 2 |

| feasible | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| feasible | 29 | 31% | 48% | 57% | 0.7 | 60 | 0 | 19 | 29.3 | 69% | 0.051 | 16.8 | 0 | vehicle_collision 18, success 9, ball_lost 2 |
