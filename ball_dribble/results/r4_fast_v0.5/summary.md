# fast {"max_speed": 0.5, "mpc_max_speed": 0.5}

| group | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| approach_angle | 5 | 100% | 100% | 88% | 0.2 | 0 | 0 | 0 | 28.7 | 97% | 0.076 | 15.9 | 0 | success 5 |
| between | 5 | 100% | 100% | 74% | 0.2 | 0 | 0 | 0 | 32.0 | 97% | 0.032 | 14.9 | 0 | success 5 |
| blocked | 5 | 0% | 0% | 100% | 0.0 | 0 | 0 | 0 | — | 35% | 0.020 | 12.4 | 0 | blocked_stop 5 |
| direct | 5 | 80% | 80% | 82% | 0.2 | 0 | 0 | 0 | 28.1 | 80% | 0.194 | 18.4 | 0 | success 4, ball_lost 1 |
| dynamic | 5 | 40% | 60% | 68% | 0.6 | 4 | 0 | 2 | 31.0 | 72% | 0.218 | 14.3 | 0 | vehicle_collision 3, success 2 |
| level0 | 10 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 28.1 | 97% | 0.032 | 13.3 | 0 | success 10 |
| level1 | 10 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 28.2 | 97% | 0.051 | 13.3 | 0 | success 10 |
| level2 | 10 | 90% | 90% | 91% | 0.1 | 0 | 0 | 0 | 28.8 | 89% | 0.125 | 13.4 | 0 | success 9, ball_lost 1 |
| level3 | 10 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 28.6 | 98% | 0.031 | 13.2 | 0 | success 10 |
| level4 | 10 | 80% | 80% | 84% | 0.3 | 0 | 0 | 0 | 29.0 | 87% | 0.135 | 13.3 | 0 | success 8, ball_lost 2 |
| level5 | 10 | 50% | 60% | 70% | 1.8 | 16 | 0 | 5 | 40.5 | 83% | 0.198 | 16.2 | 0 | success 5, vehicle_collision 4, stalled 1 |
| narrow | 5 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 28.5 | 98% | 0.037 | 15.8 | 0 | success 5 |
| near_ball | 5 | 100% | 100% | 97% | 0.4 | 0 | 0 | 0 | 31.0 | 98% | 0.117 | 14.5 | 0 | success 5 |
| near_target | 5 | 40% | 40% | 79% | 1.2 | 0 | 0 | 0 | 29.5 | 57% | 0.112 | 14.4 | 0 | stalled 3, success 2 |
| near_vehicle | 5 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 28.3 | 97% | 0.057 | 16.5 | 0 | success 5 |
| separation | 5 | 40% | 40% | 34% | 1.4 | 0 | 0 | 1 | 32.4 | 60% | 0.133 | 15.1 | 0 | ball_lost 3, success 2 |
| sudden | 5 | 80% | 80% | 82% | 0.2 | 0 | 0 | 0 | 28.3 | 80% | 0.200 | 15.4 | 0 | success 4, ball_lost 1 |

| all | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| all | 115 | 79% | 81% | 87% | 0.4 | 20 | 0 | 8 | 29.8 | 86% | 0.102 | 14.5 | 0 | success 91, ball_lost 8, vehicle_collision 7, blocked_stop 5, stalled 4 |

| feasible | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| feasible | 110 | 83% | 85% | 86% | 0.4 | 20 | 0 | 8 | 29.8 | 88% | 0.105 | 14.6 | 0 | success 91, ball_lost 8, vehicle_collision 7, stalled 4 |
