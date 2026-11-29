# improved {}

| group | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| approach_angle | 2 | 50% | 50% | 39% | 2.0 | 0 | 0 | 0 | 36.0 | 49% | 0.065 | 10.6 | 0 | success 1, ball_lost 1 |
| between | 2 | 100% | 100% | 74% | 1.5 | 0 | 0 | 0 | 31.9 | 97% | 0.030 | 12.7 | 0 | success 2 |
| level1 | 3 | 100% | 100% | 93% | 1.0 | 0 | 0 | 0 | 30.1 | 97% | 0.087 | 10.9 | 0 | success 3 |
| level2 | 3 | 67% | 67% | 62% | 2.7 | 0 | 0 | 0 | 31.2 | 69% | 0.274 | 12.3 | 0 | success 2, ball_lost 1 |
| level3 | 3 | 100% | 100% | 90% | 2.0 | 0 | 0 | 1 | 31.6 | 98% | 0.054 | 13.3 | 0 | success 3 |
| level4 | 3 | 67% | 67% | 57% | 3.7 | 0 | 0 | 1 | 31.5 | 73% | 0.183 | 12.1 | 0 | success 2, ball_lost 1 |
| narrow | 2 | 100% | 100% | 90% | 2.0 | 0 | 0 | 0 | 29.5 | 98% | 0.052 | 13.7 | 0 | success 2 |
| near_ball | 2 | 100% | 100% | 95% | 0.5 | 0 | 0 | 0 | 29.0 | 98% | 0.066 | 13.2 | 0 | success 2 |
| near_target | 2 | 100% | 100% | 88% | 1.0 | 0 | 0 | 0 | 31.9 | 99% | 0.040 | 10.2 | 0 | success 2 |
| separation | 2 | 0% | 0% | 8% | 1.5 | 0 | 0 | 1 | — | 43% | 0.065 | 10.9 | 0 | ball_lost 2 |

| all | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| all | 24 | 79% | 79% | 71% | 1.9 | 0 | 0 | 3 | 31.1 | 83% | 0.103 | 12.1 | 0 | success 19, ball_lost 5 |

| feasible | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| feasible | 24 | 79% | 79% | 71% | 1.9 | 0 | 0 | 3 | 31.1 | 83% | 0.103 | 12.1 | 0 | success 19, ball_lost 5 |
