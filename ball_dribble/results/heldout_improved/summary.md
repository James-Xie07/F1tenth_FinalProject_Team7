# improved {}

| group | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| approach_angle | 1 | 0% | 0% | 0% | 0.0 | 0 | 0 | 0 | — | 0% | 0.411 | 27.6 | 0 | ball_lost 1 |
| between | 1 | 100% | 100% | 78% | 0.0 | 0 | 0 | 0 | 38.6 | 98% | 0.042 | 17.1 | 0 | success 1 |
| direct | 1 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 26.8 | 98% | 0.044 | 21.5 | 0 | success 1 |
| level0 | 4 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 29.4 | 97% | 0.029 | 12.4 | 0 | success 4 |
| level1 | 4 | 100% | 100% | 99% | 0.2 | 0 | 0 | 0 | 29.6 | 97% | 0.053 | 12.8 | 0 | success 4 |
| level2 | 4 | 100% | 100% | 97% | 0.8 | 0 | 0 | 0 | 32.4 | 98% | 0.053 | 19.1 | 0 | success 4 |
| level3 | 4 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 29.8 | 98% | 0.024 | 20.3 | 0 | success 4 |
| level4 | 4 | 75% | 75% | 73% | 1.5 | 0 | 0 | 0 | 40.6 | 75% | 0.191 | 20.8 | 0 | success 3, ball_lost 1 |
| narrow | 1 | 100% | 100% | 90% | 3.0 | 0 | 0 | 0 | 30.9 | 98% | 0.040 | 20.8 | 0 | success 1 |
| near_ball | 1 | 100% | 100% | 87% | 1.0 | 0 | 0 | 0 | 32.1 | 97% | 0.060 | 20.6 | 0 | success 1 |
| near_target | 1 | 0% | 0% | 99% | 1.0 | 0 | 0 | 0 | — | -100% | 0.124 | 16.6 | 0 | stalled 1 |
| near_vehicle | 1 | 100% | 100% | 91% | 1.0 | 0 | 0 | 0 | 31.2 | 97% | 0.036 | 20.0 | 0 | success 1 |
| separation | 1 | 0% | 0% | 11% | 1.0 | 0 | 0 | 1 | — | 39% | 0.020 | 18.4 | 0 | ball_lost 1 |
| sudden | 1 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 27.2 | 98% | 0.044 | 17.2 | 0 | success 1 |

| all | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| all | 29 | 86% | 86% | 87% | 0.6 | 0 | 0 | 1 | 31.8 | 82% | 0.076 | 18.0 | 0 | success 25, ball_lost 3, stalled 1 |

| feasible | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| feasible | 29 | 86% | 86% | 87% | 0.6 | 0 | 0 | 1 | 31.8 | 82% | 0.076 | 18.0 | 0 | success 25, ball_lost 3, stalled 1 |
