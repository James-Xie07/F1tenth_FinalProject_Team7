# improved {}

| group | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| approach_angle | 2 | 50% | 50% | 44% | 1.0 | 0 | 0 | 0 | 35.4 | 49% | 0.093 | 10.2 | 0 | success 1, ball_lost 1 |
| between | 2 | 100% | 100% | 74% | 1.5 | 0 | 0 | 0 | 31.9 | 97% | 0.030 | 10.0 | 0 | success 2 |
| level2 | 1 | 100% | 100% | 73% | 5.0 | 0 | 0 | 0 | 32.9 | 98% | 0.062 | 10.4 | 0 | success 1 |
| level3 | 1 | 100% | 100% | 71% | 6.0 | 0 | 0 | 1 | 36.9 | 98% | 0.083 | 10.0 | 0 | success 1 |
| level4 | 1 | 100% | 100% | 84% | 3.0 | 0 | 0 | 0 | 28.6 | 97% | 0.055 | 10.4 | 0 | success 1 |
| near_ball | 1 | 100% | 100% | 91% | 1.0 | 0 | 0 | 0 | 28.5 | 97% | 0.079 | 9.7 | 0 | success 1 |
| separation | 4 | 0% | 0% | 8% | 2.5 | 0 | 0 | 1 | — | 41% | 0.155 | 10.4 | 0 | ball_lost 4 |

| all | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| all | 12 | 58% | 58% | 49% | 2.5 | 0 | 0 | 2 | 32.3 | 70% | 0.096 | 10.2 | 0 | success 7, ball_lost 5 |

| feasible | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| feasible | 12 | 58% | 58% | 49% | 2.5 | 0 | 0 | 2 | 32.3 | 70% | 0.096 | 10.2 | 0 | success 7, ball_lost 5 |
