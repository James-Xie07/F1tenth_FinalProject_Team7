# improved {"recover_reverse": true}

| group | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| approach_angle | 2 | 100% | 100% | 69% | 3.0 | 0 | 0 | 0 | 36.7 | 97% | 0.099 | 10.5 | 0 | success 2 |
| between | 2 | 100% | 100% | 64% | 0.5 | 0 | 0 | 0 | 38.5 | 97% | 0.028 | 10.0 | 0 | success 2 |
| level1 | 3 | 100% | 100% | 93% | 1.0 | 0 | 0 | 0 | 30.1 | 97% | 0.087 | 10.0 | 0 | success 3 |
| level2 | 3 | 67% | 67% | 62% | 2.7 | 0 | 0 | 0 | 31.2 | 69% | 0.274 | 10.2 | 0 | success 2, ball_lost 1 |
| level3 | 3 | 100% | 100% | 90% | 2.0 | 0 | 0 | 1 | 31.6 | 98% | 0.054 | 10.5 | 0 | success 3 |
| level4 | 3 | 67% | 67% | 57% | 3.7 | 0 | 0 | 1 | 31.5 | 73% | 0.183 | 10.3 | 0 | success 2, ball_lost 1 |
| narrow | 2 | 100% | 100% | 90% | 2.0 | 0 | 0 | 0 | 29.5 | 98% | 0.052 | 10.4 | 0 | success 2 |
| near_ball | 2 | 100% | 100% | 95% | 0.5 | 0 | 0 | 0 | 29.0 | 98% | 0.066 | 10.4 | 0 | success 2 |
| near_target | 2 | 100% | 100% | 88% | 1.0 | 0 | 0 | 0 | 31.9 | 99% | 0.040 | 9.4 | 0 | success 2 |
| separation | 2 | 0% | 0% | 18% | 5.5 | 0 | 0 | 1 | — | 59% | 0.110 | 10.2 | 0 | stalled 1, ball_lost 1 |

| all | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| all | 24 | 83% | 83% | 73% | 2.2 | 0 | 0 | 3 | 32.1 | 88% | 0.108 | 10.2 | 0 | success 20, ball_lost 3, stalled 1 |

| feasible | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| feasible | 24 | 83% | 83% | 73% | 2.2 | 0 | 0 | 3 | 32.1 | 88% | 0.108 | 10.2 | 0 | success 20, ball_lost 3, stalled 1 |
