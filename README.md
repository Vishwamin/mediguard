# DelayNav: lidar navigation among moving obstacles (2D simulation)

A small 2D Python simulation. A robot with a simulated 360° lidar (90 beams, 4 m range) must cross a 10 x 6 m area
containing 8 moving circular obstacles. I use it to study how controller settings, sensor delay, sensor noise and
obstacle-motion prediction affect collisions.

**This is not a physics simulation. It has not been run in Webots or on a real robot.**

## Controllers
- `stop_and_turn`: turns away when something is close ahead, otherwise steers to the goal.
- `dynamic_window`: a simplified dynamic window approach. It scores candidate (speed, turn) arcs on
  progress to the goal, clearance from lidar points, and speed. Clearance weight is a parameter (default 0.8).
- `lidar_predict.py`: the same scoring, but each lidar group is moved forward using a velocity estimated from lidar.

## Lidar prediction pipeline
1. `clusters.py`: group neighbouring lidar points into objects (gap limit 0.35 m, untuned).
2. `match.py`: match groups between scans after correcting for the robot's own motion (0.3 m limit, untuned).
3. `velocity.py`: velocity = movement / time, averaged over the last 5 estimates per group.
4. `lidar_predict.py`: future point = point now + estimated velocity x time, checked against the robot's path at the same moment.

## Results (200 scenarios per row, paired seeds, exact McNemar test on collisions)
**1. Original delay and noise tests** (seeds 0-199, success %, stop_and_turn / dynamic_window)

| Setting | stop_and_turn | dynamic_window |
|---|---|---|
| no delay | 42.5 | 50.0 |
| 0.8 s delay | 24.5 | 29.0 |
| 0.20 m noise | 46.0 | 37.0 |

**2. Clearance weight 0.8 vs 2.0** (seeds 1000-1199, no delay/noise): collisions 103 -> 84 (p = 0.0054).
Both had 0 timeouts. Mean time on 85 shared successes: 12.34 s vs 12.42 s (not tested).
Weight 2.0 still crashed in 42% of runs.

**3. Ideal test** (true obstacle positions and velocities given to the controller; not realistic):
collisions 76 -> 1 of 200 when obstacle velocity is used. This only shows that motion information matters.

**4. Lidar-only prediction, final test** (unused seeds 2000-2199, no delay/noise, method fixed in advance on seeds 1000-1199):

| | No prediction | Lidar prediction |
|---|---|---|
| Success | 104 | 179 |
| Collision | 96 | 21 |
| Timeout | 0 | 0 |

Crashes only without prediction: 79; only with: 4; p = 4.0e-19.

**5. Prediction under delay and noise** (seeds 3000-3199, cutoff 0.0125 for four settings):

| Setting | Collisions without | with prediction | p |
|---|---|---|---|
| delay 0.4 s | 94 | 54 | 9.0e-08 |
| delay 0.8 s | 116 | 117 | 1.0 |
| noise 0.10 m | 103 | 82 | 0.0065 |
| noise 0.20 m | 124 | 121 | 0.79 |

Prediction helped at 0.4 s delay and 0.10 m noise. No benefit was shown at 0.8 s delay or 0.20 m noise.

## Limitations
- 2D point-obstacle simulation, no robot physics; not tested in Webots or on hardware.
- The motion correction assumes the robot moves exactly as commanded.
- Obstacles move in straight lines and bounce; they do not react to the robot. Walls are not sensed.
- Constant-velocity prediction; the lidar controllers still plan from the (possibly delayed) scan.
- Grouping and matching thresholds were not tuned. Only one weight pair (0.8, 2.0) was compared.
- Experiment 5 used seeds that were then looked at; any fix developed from it needs fresh seeds.
- Even the best lidar version crashed in 10.5% of the final-test runs.

## Reproduce
```
pip install numpy scipy matplotlib pillow
python run.py            # original experiments (about 10 min)
python stats.py          # paired tests for experiment 1
python compare.py        # weight 0.8 vs 2.0
python replay.py 1000    # GIF of one run
python predict.py        # ideal test
python clusters.py       # grouping picture
python match.py          # matching accuracy
python velocity.py       # velocity error
python lidar_predict.py  # development comparison
python final_test.py     # final test on unused seeds
python stress_test.py    # delay and noise
```

## AI assistance
The simulator, controllers, experiment scripts and analysis scripts were written with Claude (Anthropic),
which also guided the experimental design. I reproduced the results on my own machine (Windows, Python 3.11),
made the clearance-weight change in `nav.py`, and ran the experiments.
