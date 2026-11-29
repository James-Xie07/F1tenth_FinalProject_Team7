# improved {}

| group | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| approach_angle | 2 | 0% | 0% | 0% | 0.5 | 0 | 0 | 0 | — | 0% | 0.097 | 10.0 | 0 | ball_lost 2 |
| between | 2 | 50% | 50% | 38% | 0.0 | 0 | 0 | 0 | 28.2 | 48% | 0.027 | 9.9 | 0 | success 1, ball_lost 1 |
| level2 | 1 | 100% | 100% | 73% | 5.0 | 0 | 0 | 0 | 32.9 | 98% | 0.062 | 10.2 | 0 | success 1 |
| level3 | 1 | 100% | 100% | 71% | 6.0 | 0 | 0 | 1 | 36.9 | 98% | 0.083 | 9.8 | 0 | success 1 |
| level4 | 1 | 100% | 100% | 84% | 3.0 | 0 | 0 | 0 | 28.6 | 97% | 0.055 | 10.1 | 0 | success 1 |
| near_ball | 1 | 100% | 100% | 91% | 1.0 | 0 | 0 | 0 | 28.5 | 97% | 0.079 | 10.0 | 0 | success 1 |
| separation | 4 | 0% | 0% | 8% | 1.2 | 0 | 0 | 1 | — | 35% | 0.110 | 8.7 | 0 | ball_lost 4 |

| all | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| all | 12 | 42% | 42% | 36% | 1.8 | 0 | 0 | 2 | 31.0 | 52% | 0.084 | 9.5 | 0 | ball_lost 7, success 5 |

| feasible | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| feasible | 12 | 42% | 42% | 36% | 1.8 | 0 | 0 | 2 | 31.0 | 52% | 0.084 | 9.5 | 0 | ball_lost 7, success 5 |
