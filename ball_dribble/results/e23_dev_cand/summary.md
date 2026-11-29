# improved {"safety_speed_aware": true, "recover_reverse": true}

| group | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| approach_angle | 2 | 100% | 100% | 74% | 2.0 | 0 | 0 | 0 | 36.1 | 97% | 0.111 | 10.4 | 0 | success 2 |
| between | 2 | 100% | 100% | 64% | 0.5 | 0 | 0 | 0 | 38.5 | 97% | 0.028 | 10.0 | 0 | success 2 |
| level1 | 3 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 28.9 | 97% | 0.076 | 10.4 | 0 | success 3 |
| level2 | 3 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 29.7 | 98% | 0.090 | 10.6 | 0 | success 3 |
| level3 | 3 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 29.3 | 98% | 0.051 | 10.7 | 0 | success 3 |
| level4 | 3 | 67% | 67% | 70% | 0.3 | 1 | 0 | 0 | 28.7 | 74% | 0.197 | 10.5 | 0 | success 2, vehicle_collision 1 |
| narrow | 2 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 28.4 | 98% | 0.044 | 10.8 | 0 | success 2 |
| near_ball | 2 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 28.3 | 98% | 0.058 | 10.6 | 0 | success 2 |
| near_target | 2 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 28.5 | 99% | 0.040 | 9.0 | 0 | success 2 |
| separation | 2 | 50% | 50% | 15% | 3.0 | 0 | 0 | 1 | 62.5 | 58% | 0.113 | 10.4 | 0 | success 1, ball_lost 1 |

| all | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| all | 24 | 92% | 92% | 84% | 0.5 | 1 | 0 | 1 | 32.0 | 91% | 0.085 | 10.4 | 0 | success 22, vehicle_collision 1, ball_lost 1 |

| feasible | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| feasible | 24 | 92% | 92% | 84% | 0.5 | 1 | 0 | 1 | 32.0 | 91% | 0.085 | 10.4 | 0 | success 22, vehicle_collision 1, ball_lost 1 |
