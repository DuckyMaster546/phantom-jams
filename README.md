# Phantom Jams on the 405

Research project by Daksh Jain (UCLA CSE, class of 2030): where phantom traffic jams start on I-405 through the Sepulveda Pass, and what would stop them.

A **phantom jam** is a stop-and-go wave with no crash or construction behind it. One driver brakes a little, the next brakes a bit harder, and the slowdown grows as it travels **backward** (upstream) through traffic.

## Project phases

| Folder | Phase | Status |
| --- | --- | --- |
| [`demo/`](demo/) | Weekend ring-road demo: jam forms with human drivers, melts under bilateral control | Done |
| [`phase1_pems/`](phase1_pems/) | Find the jams in Caltrans PeMS data, validate on I-24 MOTION | Pipeline built; no real-data results yet |
| [`phase2_sumo/`](phase2_sumo/) | SUMO comparison of human, bilateral, look-ahead, and app-advice driving | Not started |
| [`phase3_adversarial/`](phase3_adversarial/) | Robustness against cars that misbehave or send false alerts | Not started |

## Ring-road demo

30 cars (5 m each) drive on a 400 m circular road, evenly spaced, at the equilibrium speed of 32.89 km/h. Car 0 starts 0.8 m/s slower. That is the only disturbance.

- **Scenario A, human drivers (Intelligent Driver Model):** each driver only reacts to the car in front. The tiny nudge grows into stop-and-go waves that travel backward around the ring, with cars coming to a full stop.
- **Scenario B, switch to bilateral control at t = 240 s:** once the jam is fully formed, every car switches to Horn-style bilateral control, which looks at the gap ahead *and* the gap behind. The jam melts back into smooth, even flow.
- **Scenario C, bilateral control from t = 0:** the same nudge never grows.

### Run it

```bash
pip install -r requirements.txt
python demo/ring_road_demo.py
```

It takes a few seconds on a laptop and only needs numpy and matplotlib. It prints a metrics table and writes `demo/outputs/time_space_comparison.png`, `demo/outputs/speed_metrics.png`, and `demo/outputs/metrics.txt`.

### Results

Time-space diagrams. Each line is one car, coloured by speed (red = stopped, green = flowing). Cars move upward, so the backward-sloping red bands are jam waves moving upstream.

![Time-space comparison](demo/outputs/time_space_comparison.png)

![Speed metrics](demo/outputs/speed_metrics.png)

Metrics computed by the script:

```
Ring-road phantom jam demo: summary
============================================================
Ring circumference            : 400.0 m
Number of cars                : 30 (length 5.0 m each)
Equilibrium centre spacing    : 13.33 m
Equilibrium bumper gap        : 8.33 m
Equilibrium speed             : 32.89 km/h
Initial disturbance           : car 0 starts 0.8 m/s slower
Minimum gap, human run        : 0.82 m
Minimum gap, switch run       : 1.92 m
Minimum gap, bilateral from 0 : 8.09 m
Minimum speed, any run        : 0.00 km/h

Human run, steady jam window t = 350-600 s
  min / max / mean speed      : 0.00 / 48.29 / 17.67 km/h
  speed std. dev.             : 16.66 km/h
  jam wave speed              : -13.69 km/h  (negative = upstream)
  hard-braking events (a < -2.0) : 166

Switch run (bilateral ON at t = 240 s), settled window t = 303-600 s
  min / max / mean speed      : 32.78 / 33.01 / 32.89 km/h
  speed std. dev.             : 0.01 km/h
  time to damp std below 1 km/h: 33.25 s after switch
  hard-braking events after switch: 1

Bilateral from t = 0, whole run
  min / max / mean speed      : 30.01 / 32.98 / 32.89 km/h
  largest speed std. dev.     : 0.52 km/h
```

The smallest gap between any two cars over all three runs was 0.82 m, so no cars collided, and no car ever drove backward.

### Model notes

- Human drivers use the Intelligent Driver Model (IDM) with desired speed 120 km/h, time headway 0.8 s, standstill gap 1.0 m, max acceleration 0.6 m/s², and comfortable braking 1.5 m/s².
- Bilateral control: `a = 0.3*(gap_ahead - gap_behind) + 0.8*(v_ahead - 2*v + v_behind) + 0.2*(v_eq - v)`, clamped to [-4.0, 2.5] m/s². The small last term gently pulls the common speed back to the equilibrium speed, because plain bilateral control evens out the gaps but does not pick a speed.
- Time step 0.05 s, semi-implicit Euler integration, total 600 s.
