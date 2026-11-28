# baseline {}

| group | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| approach_angle | 5 | 100% | 100% | 88% | 0.2 | 0 | 0 | 0 | 29.4 | 97% | 0.064 | 10.3 | 0 | success 5 |
| between | 5 | 0% | 20% | 17% | 0.0 | 1 | 0 | 0 | 30.7 | 19% | 0.019 | 14.7 | 0 | ball_lost 4, vehicle_collision 1 |
| blocked | 5 | 0% | 0% | 15% | 1.0 | 5 | 0 | 5 | — | 35% | 0.047 | 11.9 | 0 | vehicle_collision 5 |
| direct | 5 | 0% | 60% | 63% | 0.6 | 18 | 0 | 7 | 27.9 | 62% | 0.033 | 16.5 | 0 | vehicle_collision 5 |
| dynamic | 5 | 20% | 80% | 82% | 0.2 | 6 | 0 | 2 | 30.2 | 81% | 0.059 | 11.7 | 0 | vehicle_collision 4, success 1 |
| level0 | 10 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 29.4 | 97% | 0.024 | 11.1 | 0 | success 10 |
| level1 | 10 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 29.4 | 97% | 0.024 | 11.4 | 0 | success 10 |
| level2 | 10 | 0% | 40% | 48% | 0.7 | 40 | 0 | 14 | 29.4 | 56% | 0.039 | 11.7 | 0 | vehicle_collision 10 |
| level3 | 10 | 0% | 60% | 73% | 0.4 | 14 | 0 | 7 | 30.2 | 93% | 0.024 | 11.9 | 0 | vehicle_collision 10 |
| level4 | 10 | 0% | 0% | 8% | 1.1 | 52 | 0 | 14 | — | 14% | 0.029 | 11.1 | 0 | vehicle_collision 10 |
| level5 | 10 | 0% | 0% | 4% | 1.8 | 56 | 0 | 16 | — | 14% | 0.077 | 12.0 | 0 | vehicle_collision 10 |
| narrow | 5 | 0% | 60% | 73% | 0.4 | 8 | 0 | 3 | 29.1 | 93% | 0.027 | 15.8 | 0 | vehicle_collision 5 |
| near_ball | 5 | 0% | 40% | 45% | 0.8 | 8 | 0 | 6 | 29.0 | 49% | 0.039 | 15.9 | 0 | vehicle_collision 5 |
| near_target | 5 | 0% | 80% | 87% | 0.2 | 5 | 0 | 1 | 29.1 | 96% | 0.027 | 14.5 | 0 | vehicle_collision 5 |
| near_vehicle | 5 | 80% | 100% | 100% | 0.0 | 1 | 0 | 0 | 29.4 | 97% | 0.027 | 17.2 | 0 | success 4, vehicle_collision 1 |
| separation | 5 | 0% | 0% | 8% | 1.4 | 17 | 1 | 4 | — | 30% | 0.088 | 13.9 | 0 | vehicle_collision 5 |
| sudden | 5 | 0% | 60% | 63% | 0.6 | 18 | 0 | 7 | 27.9 | 62% | 0.033 | 10.9 | 0 | vehicle_collision 5 |

| all | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| all | 115 | 26% | 52% | 57% | 0.6 | 249 | 1 | 86 | 29.4 | 64% | 0.040 | 12.6 | 0 | vehicle_collision 81, success 30, ball_lost 4 |

| feasible | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| feasible | 110 | 27% | 55% | 59% | 0.6 | 244 | 1 | 81 | 29.4 | 65% | 0.039 | 12.6 | 0 | vehicle_collision 76, success 30, ball_lost 4 |
