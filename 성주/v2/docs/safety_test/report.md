# Safety supervisor report
- log: `/home/nsj7727/sv_logs/20261110_214541`
- duration: 6417 s, ticks: 64169

## Scenarios

| # | scenario | supervisor | speed at injection (km/h) | reaction (s) | gap at reaction (m) | highest tier | min gap (m) | time to stop (s) | gap at stop (m) |
|---|---|---|---|---|---|---|---|---|---|
| 1 | static 25 -> v1 | ON | 17.8 | 0.4 | 22.3 | EMERGENCY | 1.6 | 6.7 | 2.1 |
| 2 | static 25 -> v1 | ON | 26.8 | 0.0 | 24.2 | EMERGENCY | 3.5 | 4.8 | 3.6 |
| 3 | static 25 -> v2 | ON | 0.0 | 0.0 | 3.5 | EMERGENCY | 2.5 | 0.1 | 3.5 |
| 4 | static 25 -> v1 | ON | 31.8 | 0.0 | 23.7 | EMERGENCY | 3.2 | 5.3 | 3.5 |
| 5 | cross 20 3 -> v1 | ON | 23.9 | 0.0 | 18.6 | EMERGENCY | 4.4 | 3.3 | 4.4 |
| 6 | walk 30 0 -1.2 -> v1 | ON | 20.3 | 0.0 | 29.3 | BRAKE | 9.6 | - | - |
| 7 | walk 30 0 -1.2 -> v1 | ON | 0.0 | 0.0 | 26.0 | CAUTION | 18.3 | 0.1 | 25.9 |
| 8 | static 25 -> v1 | OFF | 16.8 | 0.0 | 24.3 | EMERGENCY | 0.0 | - | - |

## Arrivals (simulator ground-truth position)

| stop | distance (m) | longitudinal (m) | lateral (m) | yaw (deg) |
|---|---|---|---|---|
| library | 0.13 | -0.13 | 0.0 | -0.0 |
| front_gate | 0.16 | -0.16 | 0.0 | -0.0 |
| library | 0.06 | -0.06 | 0.0 | -0.0 |
| front_gate | 0.15 | -0.15 | 0.0 | -0.0 |
| back_gate | 0.1 | -0.1 | 0.0 | 0.0 |
| library | 0.11 | -0.11 | 0.0 | -0.0 |

## Time share per tier

| tier | share |
|---|---|
| CRUISE | 97.0 % |
| CAUTION | 0.6 % |
| BRAKE | 1.3 % |
| EMERGENCY | 1.0 % |

## Notes
- Positions come from the simulator's ground truth, so errors are simulation-based, not sensor-based.
- Injected pedestrians are virtual objects inside the supervisor, not Autoware perception output.
- 'OFF' rows keep the supervisor's decisions in the log but publish no speed limit (comparison baseline).
