# Phantom Jams

[![CI](https://github.com/DuckyMaster546/phantom-jams/actions/workflows/ci.yml/badge.svg)](https://github.com/DuckyMaster546/phantom-jams/actions/workflows/ci.yml)
[![License: Apache 2.0](https://img.shields.io/badge/License-Apache_2.0-blue.svg)](LICENSE)

I'm Daksh, a Computer Science and Engineering student at UCLA. This project asks two questions about traffic jams that seem to come out of nowhere:

1. **Can a few connected self-driving cars smooth them out?**
2. **How old can a traffic report get before it stops helping you?**

[Live demo](https://duckymaster546.github.io/phantom-jams/) · [Paper (PDF), covers question 1](paper/phantom_jams.pdf) · [Report on question 2](reports/phase7_report.md) · [All results](RESULTS.md)

---

## What I found, in one minute

**A phantom jam** is a slowdown with no crash and no exit causing it. One driver brakes, the next brakes a little harder, and the slowdown rolls backward through traffic like a wave.

**On question 1 (in simulation):** when 10% of the cars were self-driving and could see slow traffic ahead, my most realistic test road carried about **75 more cars per hour** (`+74.5 ± 48.5 veh/h`), and the worst slowdown was about half as bad (`32.2 → 15.2 km/h`). At 2% or 5% of cars, I saw no clear gain. The traffic on that road was also much lighter than a real LA jam, so this does **not** prove that a few cars can erase big jams.

**On question 2 (with real traffic from one Nashville morning):** jams roll backward at about 20 km/h. So a report that is 3 minutes old is pointing at a jam that has already moved about 1 km. I tested a very simple fix: slide the report back by that distance.

- **When reports are blurry averages, which is how traffic companies tend to send them, the fix helped at every age I tested, from 0 to 5 minutes.** At 3 minutes old, the average mistake dropped from 18.3 to 16.2 km/h, about 11%.
- **When reports are sharp and cover one lane, the fix only helped up to about 2 minutes.** After that, just using the average speed from the last 15 minutes was better.

The predictions are still off by about 16 km/h on average, so this is a small, cheap improvement and not a solved problem.

---

## The full story

I'm writing this in the order it happened, including the parts I got wrong. Being wrong is what shaped most of this project.

### 1. I trusted the freeway sensors, and most of them weren't measuring anything

**What I was thinking:** I wanted to find phantom jams on the 405 and the 101, because that's where I kept seeing them. Caltrans has sensors in the road and shares the data for free, so I figured this would be the easy part.

**What happened:** most of that data was filled in. When a sensor is broken, the system fills the gap with an estimate based on past traffic. On the 405 through the Sepulveda Pass, **95% to 100%** of the readings I checked were filled in like this. On the 101 in LA, it was about **91% to 93%**. Averages are smooth, so they erase the exact thing I was looking for.

**What I took from it:** check where data comes from before you believe it. I had to find data that followed individual cars.

![Share of sensor data that was actually measured](results/phase1_multicorridor/pct_observed_heatmap.png)

### 2. I built a simulator, and it looked too good

**What I was thinking:** I can't put self-driving cars on the 101, so I'd build a small virtual road and test them there.

I made three kinds of self-driving car. All three have the same safety system that stops them from hitting anyone:

- **FollowerStopper** only watches the car right in front of it. (This one comes from [earlier research](#references).)
- **Cloud Look-Ahead** gets the average speed of traffic 250 to 550 meters ahead, a little late, the way a real network would deliver it.
- **Resilient Cloud** does the same, but also tries to protect itself when people cut in front of it.

**What happened:** on a simple loop with drivers I made up, the self-driving cars looked amazing. But I had made up the drivers too, so that didn't mean much.

**What I did next:** I switched to real ones. The government's NGSIM dataset recorded cars on the 101 ten times per second. I used 6,895 pairs of cars following each other to build a set of **2,928 simulated drivers** who each drive a bit differently. On drivers the model hadn't seen, it predicted following distance about 21% better than my made-up settings.

### 3. My favorite result was wrong

**What I was thinking:** if my simulator is any good, its jams should roll backward at the same speed as real ones. I measured both, and they matched within 4%. It was the best-looking number in the whole project.

**What happened:** the measuring tool itself was broken. When it was tested on fake traffic where the right answer was already known, it got only 9 out of 30 right, and was off by up to 11 km/h. The new version got **30 out of 30**, never off by more than 0.33 km/h.

With the fixed tool, the match disappeared:

| | Speed the jam rolls backward |
|---|---:|
| Real 101 in LA | `19.9 ± 1.4 km/h` |
| Real I-24 in Nashville | `19.0 to 21.2 km/h` |
| My simulator | `16.6 ± 0.4 km/h` |

My simulated jams move about 17% too slowly. I corrected the claim everywhere and wrote down [exactly what went wrong](docs/WAVE_SPEED_CORRECTION.md).

**What I took from it:** a result I want to be true needs more checking, not less. I now test my tools on fake data with a known answer first.

### 4. My biggest number came from an unfair road

**What I was thinking:** a loop has no beginning or end, so I needed a real road with an on-ramp where a jam could build up.

**What happened:** on a one-lane road, 10% self-driving cars added **265 cars per hour**. That's a huge result, so I compared the jam to the real 101. Mine was growing far faster than any real one, because every car was squeezed into one lane with no way around.

**What I did:** I built a two-lane road where drivers can change lanes, and where the jam grows at a realistic pace. The gain dropped to **75 cars per hour**. I kept both numbers here, but only the smaller one is my real result.

![Results on the realistic two-lane road](results/phase5f/bottleneck_2lane_robustness.png)

It still worked when the traffic information was 10 seconds late, and when 30% of the updates got lost.

### 5. My smartest car was the worst one

**What I was thinking:** people cut in front of cautious cars, so Resilient Cloud should win once drivers can change lanes.

**What happened:** it lost. It couldn't tell a normal lane change from someone cutting it off, so it kept panicking. On a three-lane loop it carried about 121 fewer cars per hour than the simple version.

**What I took from it:** adding more logic can make something worse. I left it unfixed and wrote it down, because it's a real result.

### 6. I got real data from Nashville

I got access to **I-24 MOTION**, where cameras record every car on about four miles of freeway. I used the westbound side on one morning, November 29, 2022. That is over **580,000 pieces of car paths**.

This picture is my favorite thing in the project. Time goes left to right, and location goes up and down. Every red stripe is one jam rolling backward through traffic, in all four lanes.

![Real phantom jams on I-24](results/phase6_i24/timespace_2022-11-29.png)

I also tried to retrain my simulated drivers and grade them on a part of the data I'd saved for testing. They passed 2 of my 4 rules. Then I found out the test road was skipping about half of the cars that merged in, which made traffic too thin for any driver to do well. So **that test can't tell me if the new drivers are better or worse**, and I kept the old ones. [Full report](reports/phase6_refit_report.md).

### 7. Someone had already done the big version

**What happened:** the CIRCLES team had already driven **100 real cars with automated speed control** on this same freeway. I'm one student with a laptop, and I wasn't going to beat that.

**What I was thinking:** I was pretty bummed out. But one detail in their paper stood out: the traffic feed they used was about **3 minutes old**, and averaged over about 800 meters of road. If jams roll backward at 20 km/h, a 3-minute-old report is about a kilometer off. Anything that uses delayed traffic data would have some version of this problem.

That gave me a smaller question that I could actually answer: **how old can a report get before it stops helping, and does sliding it back fix it?**

### 8. Testing old traffic reports

Imagine you're driving and want to know how fast traffic will be moving **500 meters ahead**, by the time you get there. I compared four ways to guess:

| Guess | How it works |
|---|---|
| **As is** | Trust the old report |
| **Slide it back** | Move the old report back at 20 km/h, for the time since it was made and the time until you arrive |
| **The usual** | Average speed at that spot over the last 15 minutes of reports you'd already have |
| **Your own speed** | Assume traffic ahead moves like you do now |

I wrote down my rules **before** running anything, so I couldn't change them to get a nicer answer. [Here's that plan](docs/REPORT_AGE_PLAN.md).

**The main test: sharp, single-lane reports.** The answer was mixed. An old report stops being the best choice after about **1 minute**. Sliding it back helped up to 2 minutes. At 3 minutes, it didn't clearly help, and the usual speed won.

![Average mistake as reports get older](results/phase7/chart1_error_vs_age_500m.png)

**The second test: blurry reports.** I averaged all four lanes over 60 seconds and 800 meters, to look like the feed the CIRCLES team described. Here, sliding it back won every time:

| Report age | As is | Slide it back | Improvement (95% range) |
|---:|---:|---:|---:|
| 0 min | 13.8 km/h | **12.6 km/h** | 1.2 (1.0 to 1.4) |
| 1 min | 16.0 km/h | **13.8 km/h** | 2.2 (1.9 to 2.6) |
| 2 min | 17.4 km/h | **15.0 km/h** | 2.4 (1.8 to 2.8) |
| 3 min | 18.3 km/h | **16.2 km/h** | 2.1 (1.4 to 2.8) |
| 5 min | 19.5 km/h | **17.2 km/h** | 2.3 (1.2 to 3.3) |

*These are average mistakes, so lower is better.*

**Why would blurry reports work better?** My best explanation is noise. One lane over 20 meters is jumpy, so sliding it back often lands you on a random fast or slow spot. Averaging a longer stretch of road keeps the shape of the jam and drops the randomness. In my follow-up tests, the fix worked best when I averaged over the longest stretch of road, 800 meters.

### 9. Then I found out I was accidentally looking into the future

**What happened:** after I had these results, a check of my code found a timing mistake. The program was rounding to the nearest report, so a "1-minute-old" report could include data from 20 seconds in the future. No real car could know that.

**What I did:** I added a test that catches it, fixed it, and ran everything again. I was ready for the result to disappear. It didn't. For reports up to 3 minutes old, the fix now wins by more than before. At 5 minutes it wins by a little less, but still clearly. The old numbers are still saved next to the new ones, so you can compare them.

### 10. Bringing it back to California

I'm from Mountain House, right next to the Altamont Pass, so I wanted to end closer to home.

- **LA (US-101) and the Bay Area (I-80):** sliding reports back gave no clear improvement. But those recordings only cover about 500 meters of road, so I could only test reports up to 30 seconds old. That's too short to say much. I kept I-80 untouched until the method was final. I had to run it a second time after fixing the timing mistake.
- **The Altamont Pass:** remember how the 405 sensors were almost all filled in? On my local commute, about **67% of the data is really measured**. There are still gaps, including one stretch of about 7 miles heading west. But it's far better than the LA and Orange County freeways I checked, which were all under 45%.

![How much Altamont Pass sensor data is real](results/phase7/chart3_altamont_coverage.png)

---

## What this project does not prove

- **Question 1 is only a simulation.** I never tested a real self-driving car. My realistic road averaged about 87 km/h, while the real 101 averaged about 31 km/h, so it was only lightly jammed.
- **Question 2 is one morning on one freeway.** Another day, or a crash, or rain, could change the answer.
- **My blurry reports are a copy.** I made them from camera data to look like a company's feed. I didn't have a real one.
- **The fix isn't perfect in every lane.** With sharp 3-minute-old reports, it helped the left lane and hurt the right lane. It also needs a backup plan for when the spot it points to has no data.
- **The idea of moving traffic data along with the jam isn't mine.** [Treiber and Helbing](#references) did it in 2002, and the CIRCLES team used a trained model to predict 3 minutes ahead. My part is testing the simplest version in a strict way, and showing when it works and when it doesn't.

## What I'd do next

1. Run the exact same test on another Nashville day that I haven't looked at.
2. Try it with a real company's traffic feed.
3. Mix the slid-back report with the usual speed. An early try looked good, but I picked the mix using the same data, so that isn't a fair test yet.
4. Teach Resilient Cloud the difference between a lane change and a cut-in.

---

## Run it yourself

```bash
git clone https://github.com/DuckyMaster546/phantom-jams.git
cd phantom-jams
python -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt

pytest -q                               # 267 tests
python scripts/check_paper_numbers.py   # checks the paper's numbers against the saved results
```

The main experiments:

```bash
python phase5_trajectories/phase5f_2lane_robustness.py   # self-driving cars on the two-lane road
python phase7_report_age/run_main.py                     # old traffic reports
python phase7_report_age/extra_checks.py                 # 20 extra tests of the report result
```

Some of these need raw data that isn't stored here, because it's huge and has its own rules. [`docs/DATA_SOURCES.md`](docs/DATA_SOURCES.md) explains where to get it. The saved results are all in [`results/`](results/).

## Find your way around

| Folder | What's inside |
|---|---|
| `phase1_pems/` | Checking the Caltrans freeway sensors |
| `phase2_sim/`, `phase3_*/`, `phase4_multilane/` | The first simulators, cut-ins, fake alerts, and three lanes |
| `phase5_trajectories/` | Real 101 drivers and the realistic roads |
| `phase6_i24/` | Nashville data, and the fixed tool for measuring jam speed |
| `phase7_report_age/` | How old a traffic report can get, plus the Altamont Pass |
| `reports/`, `docs/` | Detailed reports, plans written in advance, and corrections |
| `results/` | Every saved number and chart |
| `web/` | The live demo |

## AI help

I used AI tools a lot. They wrote much of the code, ran experiments, helped draft this page, and helped check the work, including catching the mistakes in parts 3 and 9. I chose the questions, the data and the direction, decided what to keep and what to drop, and I'm responsible for what's here.

## References

1. Y. Sugiyama et al., "Traffic jams without bottlenecks," *New Journal of Physics* 10, 033001, 2008.
2. M. Treiber, A. Hennecke and D. Helbing, "Congested traffic states in empirical observations and microscopic simulations," *Physical Review E* 62(2), 2000.
3. M. Treiber and D. Helbing, "Reconstructing the spatio-temporal traffic dynamics from stationary detector data," *Cooper@tive Tr@nsport@tion Dyn@mics* 1, 2002. [arXiv:cond-mat/0202247](https://arxiv.org/abs/cond-mat/0202247)
4. A. Kesting, M. Treiber and D. Helbing, "General lane-changing model MOBIL for car-following models," *Transportation Research Record* 1999, 2007.
5. C. Thiemann, M. Treiber and A. Kesting, "Estimating acceleration and lane-changing dynamics from next generation simulation trajectory data," *Transportation Research Record* 2088, 2008.
6. R. E. Stern et al., "Dissipation of stop-and-go waves via control of autonomous vehicles: Field experiments," *Transportation Research Part C* 89, 2018. (FollowerStopper)
7. J. W. Lee et al., "Traffic Control via Connected and Automated Vehicles (CAVs): An Open-Road Field Experiment with 100 CAVs," *IEEE Control Systems* 45(1), 28–60, 2025. [arXiv:2402.17043](https://arxiv.org/abs/2402.17043) (CIRCLES)
8. H. Wang et al., "Hierarchical Speed Planner for Automated Vehicles: A Framework for Lagrangian Variable Speed Limit in Mixed-Autonomy Traffic," *IEEE Control Systems* 45(1), 111–138, 2025. [arXiv:2402.16993](https://arxiv.org/abs/2402.16993) (CIRCLES)
9. D. Gloudemans et al., "I-24 MOTION: An instrument for freeway traffic science," *Transportation Research Part C* 155, 104311, 2023. (Nashville data)
10. U.S. Department of Transportation, FHWA, "Next Generation Simulation (NGSIM) Vehicle Trajectories and Supporting Data," 2016. DOI: `10.21949/1504477`. (US-101 and I-80 data)
11. Caltrans Performance Measurement System (PeMS). (Freeway sensor data)

## License

[Apache 2.0](LICENSE). Copyright 2026 Daksh Jain. The datasets keep their own licenses.
