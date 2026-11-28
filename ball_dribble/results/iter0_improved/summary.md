# improved {}

| group | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| approach_angle | 5 | 100% | 100% | 88% | 0.4 | 0 | 0 | 0 | 29.0 | 97% | 0.062 | 11.7 | 0 | success 5 |
| between | 5 | 0% | 0% | 0% | 0.4 | 0 | 0 | 0 | — | 1% | 0.239 | 15.2 | 0 | ball_lost 5 |
| blocked | 5 | 20% | 20% | 48% | 1.0 | 0 | 0 | 0 | 36.6 | 49% | 0.300 | 14.3 | 1 | stalled 2, blocked_stop 2, success 1 |
| direct | 5 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 29.3 | 97% | 0.048 | 18.4 | 4 | success 5 |
| dynamic | 5 | 100% | 100% | 99% | 0.2 | 0 | 0 | 0 | 29.5 | 97% | 0.043 | 14.7 | 3 | success 5 |
| level0 | 10 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 29.5 | 97% | 0.032 | 9.3 | 0 | success 10 |
| level1 | 10 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 29.4 | 97% | 0.040 | 12.1 | 0 | success 10 |
| level2 | 10 | 100% | 100% | 100% | 0.1 | 0 | 0 | 0 | 29.5 | 98% | 0.045 | 15.2 | 9 | success 10 |
| level3 | 10 | 100% | 100% | 99% | 0.2 | 0 | 0 | 0 | 30.2 | 98% | 0.030 | 18.5 | 16 | success 10 |
| level4 | 10 | 90% | 90% | 98% | 0.5 | 0 | 0 | 0 | 29.9 | 90% | 0.203 | 19.2 | 3 | success 9, stalled 1 |
| level5 | 10 | 20% | 40% | 67% | 3.2 | 16 | 0 | 1 | 41.4 | 70% | 0.383 | 22.0 | 27 | vehicle_collision 6, stalled 2, success 2 |
| narrow | 5 | 80% | 80% | 83% | 0.2 | 0 | 0 | 0 | 29.9 | 84% | 0.199 | 17.5 | 11 | success 4, stalled 1 |
| near_ball | 5 | 100% | 100% | 99% | 0.6 | 0 | 0 | 0 | 33.0 | 98% | 0.087 | 15.7 | 27 | success 5 |
| near_target | 5 | 40% | 40% | 84% | 0.6 | 0 | 0 | 0 | 39.1 | 59% | 0.201 | 13.4 | 15 | success 2, stalled 2, ball_lost 1 |
| near_vehicle | 5 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 29.5 | 98% | 0.052 | 15.1 | 0 | success 5 |
| separation | 5 | 20% | 20% | 23% | 1.6 | 0 | 0 | 1 | 29.2 | 53% | 0.171 | 13.6 | 0 | ball_lost 3, success 1, stalled 1 |
| sudden | 5 | 100% | 100% | 99% | 0.6 | 0 | 0 | 0 | 32.5 | 97% | 0.064 | 14.5 | 21 | success 5 |

| all | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| all | 115 | 77% | 79% | 85% | 0.6 | 16 | 0 | 2 | 30.7 | 84% | 0.123 | 15.5 | 137 | success 89, ball_lost 9, stalled 9, vehicle_collision 6, blocked_stop 2 |

| feasible | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| feasible | 110 | 80% | 82% | 86% | 0.6 | 16 | 0 | 2 | 30.7 | 86% | 0.115 | 15.6 | 136 | success 88, ball_lost 9, stalled 7, vehicle_collision 6 |
