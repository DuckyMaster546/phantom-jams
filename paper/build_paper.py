#!/usr/bin/env python3
"""Reproducible build script for paper/phantom_jams_405.pdf.

Reads verified figures from the repository, writes paper/phantom_jams_405.html,
and renders a publication-style 4-page PDF via headless Chrome.
"""

from __future__ import annotations

import base64
import shutil
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
PAPER_DIR = Path(__file__).resolve().parent
HTML_OUT = PAPER_DIR / "phantom_jams_405.html"
PDF_OUT = PAPER_DIR / "phantom_jams_405.pdf"


def img_data_uri(rel_path: str) -> str:
    p = ROOT / rel_path
    if not p.exists():
        raise FileNotFoundError(f"Missing figure: {p}")
    b64 = base64.b64encode(p.read_bytes()).decode("ascii")
    return f"data:image/png;base64,{b64}"


def build_html() -> str:
    fig_p3 = img_data_uri("phase3_resilient/figures/phase3_sensitivity_and_tradeoff.png")
    fig_p4 = img_data_uri("phase4_multilane/figures/phase4_multilane_comparison.png")
    fig_adv = img_data_uri("phase3_adversarial/figures/adversarial_attack_defense.png")

    return f"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8" />
<title>Phantom Jams on the 405 — Technical Write-Up</title>
<style>
  @page {{
    size: letter;
    margin: 0.44in 0.50in 0.48in 0.50in;
    @bottom-center {{
      content: "Daksh Jain · Phantom Jams on the 405 · Page " counter(page) " of " counter(pages);
      font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, Helvetica, Arial, sans-serif;
      font-size: 7.5pt;
      color: #64748b;
    }}
  }}
  * {{ box-sizing: border-box; }}
  body {{
    font-family: "Georgia", "Times New Roman", serif;
    font-size: 8.1pt;
    line-height: 1.26;
    color: #111827;
    margin: 0;
    padding: 0;
  }}
  .header {{
    border-bottom: 1.5px solid #0f172a;
    padding-bottom: 8px;
    margin-bottom: 10px;
  }}
  h1 {{
    font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, Helvetica, Arial, sans-serif;
    font-size: 14.5pt;
    line-height: 1.2;
    font-weight: 700;
    color: #0f172a;
    margin: 0 0 5px 0;
    letter-spacing: -0.01em;
  }}
  .meta {{
    font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, Helvetica, Arial, sans-serif;
    font-size: 8.1pt;
    color: #334155;
    line-height: 1.35;
  }}
  .meta a {{
    color: #1d4ed8;
    text-decoration: none;
  }}
  .abstract-box {{
    background: #f8fafc;
    border-left: 3px solid #1d4ed8;
    padding: 7px 10px;
    margin: 0 0 9px 0;
    font-size: 8.55pt;
  }}
  .abstract-box strong {{
    font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, Helvetica, Arial, sans-serif;
    color: #0f172a;
    text-transform: uppercase;
    font-size: 7.6pt;
    letter-spacing: 0.04em;
  }}
  .rq-box {{
    background: #eff6ff;
    border: 1px solid #bfdbfe;
    border-radius: 3px;
    padding: 6px 9px;
    margin: 6px 0 8px 0;
    font-style: italic;
    font-size: 8.75pt;
    color: #1e3a8a;
  }}
  h2 {{
    font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, Helvetica, Arial, sans-serif;
    font-size: 10.3pt;
    font-weight: 700;
    color: #0f172a;
    margin: 7px 0 3px 0;
    padding-bottom: 2px;
    border-bottom: 0.75px solid #cbd5e1;
    page-break-after: avoid;
  }}
  h3 {{
    font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, Helvetica, Arial, sans-serif;
    font-size: 8.9pt;
    font-weight: 700;
    color: #1e293b;
    margin: 6px 0 2px 0;
    page-break-after: avoid;
  }}
  p {{
    margin: 0 0 4.5px 0;
    text-align: justify;
  }}
  ul {{
    margin: 2px 0 6px 0;
    padding-left: 16px;
  }}
  li {{
    margin-bottom: 2.5px;
    text-align: justify;
  }}
  table {{
    width: 100%;
    border-collapse: collapse;
    margin: 5px 0 7px 0;
    font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, Helvetica, Arial, sans-serif;
    font-size: 7.55pt;
    line-height: 1.25;
    page-break-inside: avoid;
  }}
  th {{
    background: #0f172a;
    color: #ffffff;
    font-weight: 600;
    text-align: left;
    padding: 3px 4.5px;
    border: 0.5px solid #0f172a;
  }}
  td {{
    padding: 2.5px 4.5px;
    border-bottom: 0.5px solid #cbd5e1;
    vertical-align: top;
  }}
  tr:nth-child(even) td {{
    background: #f8fafc;
  }}
  tr.highlight td {{
    background: #eff6ff;
    font-weight: 600;
  }}
  .num {{
    text-align: right;
    font-variant-numeric: tabular-nums;
    white-space: nowrap;
  }}
  .figure {{
    margin: 6px 0 7px 0;
    text-align: center;
    page-break-inside: avoid;
  }}
  .figure img {{
    max-width: 100%;
    height: auto;
    border: 0.5px solid #cbd5e1;
    border-radius: 2px;
  }}
  .caption {{
    font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, Helvetica, Arial, sans-serif;
    font-size: 7.45pt;
    color: #475569;
    margin-top: 3px;
    text-align: left;
    line-height: 1.3;
  }}
  .page-break {{
    page-break-before: always;
  }}
  .refs {{
    font-size: 6.9pt;
    line-height: 1.21;
    padding-left: 14px;
    margin: 3px 0 0 0;
    column-count: 2;
    column-gap: 16px;
  }}
  .refs li {{
    margin-bottom: 2px;
    text-align: left;
  }}
  .refs a {{
    color: #1d4ed8;
    text-decoration: none;
  }}
  .two-col {{
    display: flex;
    gap: 12px;
  }}
  .two-col > div {{
    flex: 1;
  }}
  code {{
    font-family: "SFMono-Regular", Consolas, "Liberation Mono", Menlo, monospace;
    font-size: 7.9pt;
    background: #f1f5f9;
    padding: 0.5px 3px;
    border-radius: 2px;
  }}
</style>
</head>
<body>

<!-- ==================== PAGE 1 ==================== -->
<div class="header">
  <h1>Phantom Jams on the 405: Empirical PeMS Audit, Cut-In-Resilient Mixed-Autonomy Control, and Multi-Lane Evaluation</h1>
  <div class="meta">
    <strong>Daksh Jain</strong> · B.S. Computer Science &amp; Engineering, University of California, Los Angeles (Class of 2030) · December 2026<br />
    Repository: <a href="https://github.com/DuckyMaster546/phantom-jams-405">github.com/DuckyMaster546/phantom-jams-405</a> ·
    Interactive Visualizer: <a href="https://duckymaster546.github.io/phantom-jams-405/">duckymaster546.github.io/phantom-jams-405</a> ·
    License: Apache 2.0
  </div>
</div>

<div class="abstract-box">
  <strong>Abstract.</strong> Classic ring-road experiments show that a single self-driving car can smooth stop-and-go "phantom" traffic jams by leaving a buffer gap and driving steadily. On real freeways, however, large gaps invite impatient human drivers to cut in, and cloud-based speed advisories suffer from network lag or false reports. This study evaluates mixed-autonomy wave damping across four stages: (1) an empirical audit of real Caltrans PeMS 5-minute loop-detector data across five Southern California corridors in Nov–Dec 2026; (2) 1D corridor benchmarks with communication delay and impatient cut-ins (30 paired seeds); (3) a 3-lane highway benchmark with natural MOBIL lane changes (210 vehicles, 5 paired seeds); and (4) an adversarial stress test of fake slowdown alerts and physical brake-checks (7,020 runs). Our audit finds that 95–100% of Sepulveda Pass I-405 PeMS cells were offline and replaced by smooth historical templates, showing why raw loop data cannot be used without health checks. In 1D simulations, plain Cloud Look-Ahead raises throughput from 1,362.8 to 1,866.2 veh/hr without cut-ins, but falls below all-human traffic (1,243.8 veh/hr) when cut-ins are enabled. An event-driven Resilient Cloud controller recovers flow (+150.2 veh/hr at 5% AV) and cuts hard braking by 83% versus human traffic, though it does not statistically beat all-human throughput. Surprisingly, on a 3-lane road with natural MOBIL lane changes, the winner flips: plain Cloud Look-Ahead beats all-human traffic (+264.7 veh/hr and 0.0 hard brakes at 10% AV), while Resilient Cloud's detector triggers lane-change churn on 3 of 10 runs. Finally, a simple 3-of-N consensus filter blocks up to 5 cars sending fake slowdown alerts (holding 1,876.9 veh/hr), but cannot stop even 1 car that physically brake-checks traffic (1,144.5 veh/hr).
</div>

<h2>1. Introduction and Research Question</h2>
<p>
  Stop-and-go traffic waves—often called "phantom jams"—can form on busy freeways with no crash, lane drop, or work zone, purely from human reaction delays amplifying small braking events [1]. Prior field and simulation studies show that a small fraction of automated vehicles (AVs) acting as mobile traffic dampers can smooth these waves. Yet deploying wave-damping controllers on a real multi-lane freeway like Los Angeles's Interstate 405 raises practical failure modes that single-lane tests omit: impatient drivers cutting into the buffer gaps AVs leave, delayed or untrustworthy traffic advisories, and patchy roadside sensor infrastructure. This work is anchored on one central question:
</p>
<div class="rq-box">
  "Can a small share of self-driving cars still smooth stop-and-go highway traffic when impatient human drivers cut into the gaps they leave, and when the traffic alerts they rely on are delayed or fake?"
</div>
<p>
  Rather than assuming simulation wins automatically transfer to real freeways, we pair an empirical sensor-health audit of Caltrans PeMS data with paired-seed microsimulation benchmarks (reporting 95% Student-<em>t</em> confidence intervals and zero-collision safety checks), a natural 3-lane MOBIL testbed, and an adversarial stress test. All code, data summaries, 146 automated tests, and a browser visualizer are open-sourced under Apache 2.0.
</p>

<h2>2. Related Work and Verified Gaps</h2>
<p>
  Three foundational mixed-autonomy studies frame this project, each leaving a specific gap that our benchmarks directly target:
</p>
<ul>
  <li><strong>Stern et al. (2018) [4] — Single-lane ring-road field experiment.</strong> One controlled vehicle among 21–22 cars on a 260 m circular track cut speed spread by 49.5–80.8% and fuel use by 22.1–42.5%, though throughput changed by +14.1% (Exp. A), +9.8% (Exp. B), and <strong>&minus;2.5% (Exp. C)</strong>. The experiment ran at low speeds (6.25–8.00 m/s), had no lane changes by design, coached human drivers to close gaps, and relied on an external observer for some controllers. Crucially, the authors explicitly warned that in multi-lane traffic, <em>"large gaps may trigger additional lane changing, which may reduce the effectiveness of the strategy."</em></li>
  <li><strong>Horn (2013) [2] and Horn &amp; Wang (2018) [3] — Bilateral control.</strong> Bilateral control stabilizes flow using both front and rear spacing/velocity, eliminating waves in simulation. However, it requires rear-facing sensors, its evidence is simulation-only (with lane-change tests assuming the entire line is bilaterally controlled), and Horn's Footnote 4 notes that drivers may be reluctant to leave gaps ahead that <em>"non-cooperating drivers from other lanes may populate."</em></li>
  <li><strong>CIRCLES / MegaVanderTest — Lee et al. (2024) [5] and Ameli et al. (2024) [6].</strong> A landmark open-road test deployed 100 connected speed-controlled vehicles on I-24 near Nashville using LTE speed targets from a central Speed Planner. Engagement rose from 38% (Nov 16) to 78% (Nov 17) as driver comfort and communications improved, and active vehicles visibly damped local waves, though low penetration meant waves were not fully eliminated. Key reported field challenges included outside INRIX traffic-feed latency of <strong>3–5 minutes (up to 10 minutes)</strong>, mixed vehicle models with uneven radar availability, and the need for a dedicated <em>lane-change recovery controller</em> when other drivers cut in front. (Note: Lee et al. [5] report first field observations via fuel maps rather than an open-road headline percentage; its 10% and 24% fuel-reduction figures come from platoon simulations in the supplement.)</li>
</ul>
<p>
  <strong>Connection to recent UCLA mobility and autonomy research.</strong> Our focus on imperfect shared information, reactive traffic, and honest sim-to-real boundaries aligns with recent UCLA research: <em>MDrive</em> [7] shows across 225 closed-loop scenarios that sharing perception does not automatically improve planning and can hurt in dense traffic; <em>QuantV2X</em> [8] identifies communication latency and temporal asynchrony as primary deployment bottlenecks (cutting latency 3.2&times;); <em>Adv-BMT</em> [9] generates closed-loop adversarial traffic interactions; <em>Editing Driver Character</em> [10] models courtesy and aggressiveness in mixed driving; and <em>SCAPE</em> [11] highlights how average metrics obscure scenario-specific sim-to-real gaps.
</p>

<!-- ==================== PAGE 2 ==================== -->
<h2>3. Phase 1: Empirical Caltrans PeMS Multi-Corridor Audit</h2>
<p>
  Before building simulations, we audited real Caltrans PeMS 5-minute station data across five non-holiday weekdays (Nov 17–18, Dec 1–2, and Dec 9, 2026) covering five Southern California corridors: District 7 I-405 (Sepulveda Pass), District 12 I-405 (Orange County), and District 7 I-10, I-210, and US-101. Our wave detector thresholds speeds below 45 km/h, extracts connected space-time congestion components, fits linear wave fronts, and classifies upstream stop-and-go waves (&minus;25 to &minus;10 km/h, <em>R</em><sup>2</sup> &ge; 0.6).
</p>

<table>
  <thead>
    <tr>
      <th>Corridor (5 weekdays: Nov–Dec 2026)</th>
      <th class="num">Total Stns</th>
      <th class="num">Live &ge;50%</th>
      <th class="num">Imputed 0%</th>
      <th class="num">Max Gap (mi)</th>
      <th class="num">Upstream Waves</th>
      <th>Audit Status / Key Finding</th>
    </tr>
  </thead>
  <tbody>
    <tr class="highlight">
      <td>D7 I-405 Sepulveda Pass (NB / SB)</td>
      <td class="num">21 / 23</td>
      <td class="num">0 / 0</td>
      <td class="num">95.2% / 100%</td>
      <td class="num">&mdash;</td>
      <td class="num">0 / 0</td>
      <td>Offline all 5 days; PeMS fills with identical day-of-week templates</td>
    </tr>
    <tr>
      <td>D12 I-405 Orange County (NB / SB)</td>
      <td class="num">68 / 70</td>
      <td class="num">14–28 / 11–19</td>
      <td class="num">55.9–77.2%</td>
      <td class="num">1.78–2.80</td>
      <td class="num">0 / 0</td>
      <td>Live; recurrent peaks (1 stationary SB queue at &minus;6.37 km/h, <em>R</em><sup>2</sup>=0.81)</td>
    </tr>
    <tr>
      <td>D7 I-10 (EB / WB)</td>
      <td class="num">121 / 118</td>
      <td class="num">25–31 / 31–40</td>
      <td class="num">66.1–77.7%</td>
      <td class="num">4.33–8.15</td>
      <td class="num">0 / 1</td>
      <td>Live; 1 candidate upstream wave on WB (&minus;10.51 km/h), 11 stationary</td>
    </tr>
    <tr>
      <td>D7 I-210 (EB / WB)</td>
      <td class="num">82 / 90</td>
      <td class="num">34–36 / 31–37</td>
      <td class="num">53.7–64.4%</td>
      <td class="num">2.85–9.02</td>
      <td class="num">0 / 0</td>
      <td>Live; best live coverage (32–43% obs), 4 stationary queues on WB</td>
    </tr>
    <tr>
      <td>D7 US-101 (NB / SB)</td>
      <td class="num">89 / 98</td>
      <td class="num">6–7 / 7–9</td>
      <td class="num">90.8–93.3%</td>
      <td class="num">21.89–33.60</td>
      <td class="num">0 / 0</td>
      <td>LA County 0/65 NB &amp; 0/71 SB live; all live stations are in Ventura County</td>
    </tr>
  </tbody>
</table>

<p>
  <strong>Key empirical takeaway:</strong> Across all 219 District 7 I-405 mainline stations on Dec 2, 2026, only 8 (3.7%) reported any live observations. In Sepulveda Pass, 20 of 21 NB stations and all 23 SB stations reported <code>0% observed</code> (only Ventura Blvd NB reported 25%). Because PeMS silently fills offline detectors with smooth historical day-of-week cluster templates, Tuesdays Nov 17 and Dec 1 are byte-for-byte identical on imputed stations—erasing real propagating waves. Even on live corridors (I-405 OC, I-10, I-210), 2–9 mile gaps between working loops and 5-minute aggregation blur individual stop-and-go waves, yielding only 1 candidate upstream wave across 50 corridor-days. Any highway control system relying on roadside loop feeds must audit live-observation share first.
</p>

<h2>4. Phases 2 &amp; 3: 1D Corridor Benchmarks, Latency, and Cut-In Resilience</h2>
<p>
  <strong>Experimental setup.</strong> We simulate 100 vehicles on a 2,000 m closed loop (density 50 veh/km) for 600 s (measuring the final 400 s after warm-up) across <strong>30 paired random seeds</strong>, reporting mean &plusmn; 95% Student-<em>t</em> CI and paired differences. Human drivers follow zero-delay Intelligent Driver Model (IDM) dynamics with heterogeneous time headways, desired speeds, and acceleration limits (only Cloud Look-Ahead AVs have a telemetry delay &tau;<sub>cloud</sub>). We compare five controllers: All-Human (0% AV), Bilateral Control [2], FollowerStopper [4], <strong>Cloud Look-Ahead</strong> (which adjusts speed from the delayed downstream average speed, &tau;<sub>cloud</sub> = 2 s), Gap-Ceiling Cloud (hard cap on AV gap), and our event-driven <strong>Resilient Cloud</strong> controller. When cut-ins are enabled, an impatient human car teleports into any AV gap exceeding 28 m to model aggressive merging. All runs verified <strong>0 collisions</strong>.
</p>
<p>
  <strong>Phase 2 findings (latency &amp; failure modes).</strong> At 5% AV without cut-ins, Bilateral control fails to damp mixed traffic (1,374.3 veh/hr, 597.3 hard brakes vs. All-Human 1,362.8 veh/hr, 460.0 hard brakes), and FollowerStopper cuts hard braking (30.8) without raising throughput (1,359.9 veh/hr). Cloud Look-Ahead raises throughput to 1,890.1 veh/hr at &tau;=0 s and degrades gracefully under communication lag: 1,866.2 (&tau;=2 s), 1,825.5 (&tau;=5 s), 1,743.5 (&tau;=10 s), and 1,512.1 veh/hr (&tau;=20 s). However, turning cut-ins ON collapses Cloud Look-Ahead to 1,243.8 veh/hr at 5% AV and 1,025.3 veh/hr at 10% AV—<strong>worse than all-human driving</strong>—because large smoothing gaps trigger repeated merges (58.9 to 99.7 cut-ins/run).
</p>
<p>
  <strong>Phase 3 Resilient Cloud controller.</strong> Hard-capping gaps (Gap-Ceiling Cloud) prevents cut-ins but destroys smoothing even when cut-ins are off (1,308.3 veh/hr, 542.4 hard brakes). Resilient Cloud instead monitors sudden drops in front spacing to detect a cut-in event, briefly tightens its headway during a recovery hold, and otherwise behaves identically to Cloud Look-Ahead.
</p>

<table>
  <thead>
    <tr>
      <th>Controller (1D loop, 30 seeds, &tau;<sub>cloud</sub>=2 s)</th>
      <th class="num">Cut-ins</th>
      <th class="num">Throughput (veh/hr)</th>
      <th class="num">&Delta; vs Human (95% CI)</th>
      <th class="num">Speed Std (km/h)</th>
      <th class="num">Hard Brakes</th>
      <th class="num">Cut-Ins</th>
    </tr>
  </thead>
  <tbody>
    <tr>
      <td>Human baseline (0% AV)</td>
      <td class="num">Off / On</td>
      <td class="num">1,362.8 &plusmn; 29.9</td>
      <td class="num">&mdash;</td>
      <td class="num">29.9 &plusmn; 0.9</td>
      <td class="num">460.0</td>
      <td class="num">0.0</td>
    </tr>
    <tr>
      <td>Cloud Look-Ahead / Resilient (5% AV)</td>
      <td class="num">Off</td>
      <td class="num">1,866.2 &plusmn; 31.6</td>
      <td class="num">+503.4 [+473.4, +533.4]</td>
      <td class="num">4.5 &plusmn; 0.6</td>
      <td class="num">0.0</td>
      <td class="num">0.0</td>
    </tr>
    <tr>
      <td>Cloud Look-Ahead (5% AV)</td>
      <td class="num">On</td>
      <td class="num">1,243.8 &plusmn; 110.6</td>
      <td class="num">&minus;119.0 [&minus;217.3, &minus;20.7]</td>
      <td class="num">12.5 &plusmn; 1.1</td>
      <td class="num">150.9</td>
      <td class="num">58.9</td>
    </tr>
    <tr class="highlight">
      <td>Resilient Cloud (5% AV)</td>
      <td class="num">On</td>
      <td class="num">1,394.0 &plusmn; 76.1</td>
      <td class="num">+31.2 [&minus;34.2, +96.7]</td>
      <td class="num">15.4 &plusmn; 1.9</td>
      <td class="num">77.9</td>
      <td class="num">51.8</td>
    </tr>
    <tr>
      <td>Cloud Look-Ahead (10% AV)</td>
      <td class="num">On</td>
      <td class="num">1,025.3 &plusmn; 145.2</td>
      <td class="num">&minus;337.5 [&minus;469.7, &minus;205.4]</td>
      <td class="num">11.2 &plusmn; 1.2</td>
      <td class="num">115.6</td>
      <td class="num">99.7</td>
    </tr>
    <tr class="highlight">
      <td>Resilient Cloud (10% AV)</td>
      <td class="num">On</td>
      <td class="num">1,394.3 &plusmn; 100.8</td>
      <td class="num">+31.6 [&minus;51.2, +114.3]</td>
      <td class="num">12.4 &plusmn; 2.3</td>
      <td class="num">94.0</td>
      <td class="num">72.7</td>
    </tr>
  </tbody>
</table>

<p>
  <strong>Honest tradeoff:</strong> With cut-ins enabled, Resilient Cloud recovers <strong>+150.2 veh/hr</strong> (95% CI [+80.5, +220.0]) over Cloud Look-Ahead at 5% AV and <strong>+369.1 veh/hr</strong> ([+256.8, +481.4]) at 10% AV, while cutting hard braking by 83% vs. all-human traffic (77.9 vs. 460.0). However, its paired difference vs. all-human throughput crosses zero (+31.2 veh/hr, CI [&minus;34.2, +96.7]), so it <em>recovers</em> lost flow and makes traffic calmer rather than clearly beating all-human capacity under aggressive cut-ins.
</p>

<div class="figure">
  <img src="{fig_p3}" alt="Phase 3 cut-in resilience comparison" style="width: 55%; height: auto;" />
  <div class="caption"><strong>Figure 1.</strong> Phase 3 sensitivity to cut-in threshold and cloud latency (5% AV, cut-ins ON) and the throughput vs. hard-brake tradeoff (30 paired seeds, mean &plusmn; 95% CI). Resilient Cloud holds steady throughput (~1,394 veh/hr) and low hard braking across latencies up to 10 s while plain Cloud Look-Ahead degrades.</div>
</div>

<!-- ==================== PAGE 3 ==================== -->
<h2>5. Phase 4: Multi-Lane Highway with Natural MOBIL Lane Changes</h2>
<p>
  Because Phase 3's 1D cut-ins were modeled as forced gap teleports, Phase 4 upgrades the simulator to a <strong>3-lane, 2,000 m periodic highway with 210 vehicles</strong> (70 per lane), where human drivers make natural, safety-checked lane changes using the MOBIL incentive criterion while AVs stay in their assigned lane. We ran 5 paired seeds across 5 configurations (25 runs total, 0 collisions, &tau;<sub>cloud</sub> = 2 s).
</p>

<table>
  <thead>
    <tr>
      <th>Controller (3-lane MOBIL, 210 cars, 5 seeds)</th>
      <th class="num">Throughput (veh/hr)</th>
      <th class="num">&Delta; vs Human (95% CI)</th>
      <th class="num">Mean Speed (km/h)</th>
      <th class="num">Speed Std</th>
      <th class="num">Hard Brakes</th>
      <th class="num">Natural Cut-Ins</th>
    </tr>
  </thead>
  <tbody>
    <tr>
      <td>All-Human (0% AV)</td>
      <td class="num">7,282.2 &plusmn; 62.8</td>
      <td class="num">&mdash;</td>
      <td class="num">69.36</td>
      <td class="num">1.58</td>
      <td class="num">8.0</td>
      <td class="num">10.4</td>
    </tr>
    <tr class="highlight">
      <td>Cloud Look-Ahead (5% AV)</td>
      <td class="num">7,414.3 &plusmn; 50.9</td>
      <td class="num">+132.0 [+116.2, +147.9]</td>
      <td class="num">70.61</td>
      <td class="num">1.18</td>
      <td class="num">4.0</td>
      <td class="num">5.8</td>
    </tr>
    <tr class="highlight">
      <td>Cloud Look-Ahead (10% AV)</td>
      <td class="num">7,547.0 &plusmn; 103.9</td>
      <td class="num">+264.7 [+214.8, +314.7]</td>
      <td class="num">71.88</td>
      <td class="num">0.78</td>
      <td class="num">0.0</td>
      <td class="num">0.2</td>
    </tr>
    <tr>
      <td>Resilient Cloud (5% AV)</td>
      <td class="num">7,294.2 &plusmn; 296.4</td>
      <td class="num">+12.0 [&minus;336.2, +360.2]</td>
      <td class="num">69.47</td>
      <td class="num">2.62</td>
      <td class="num">10.8</td>
      <td class="num">18.0</td>
    </tr>
    <tr>
      <td>Resilient Cloud (10% AV)</td>
      <td class="num">7,201.0 &plusmn; 590.1</td>
      <td class="num">&minus;81.2 [&minus;685.7, +523.2]</td>
      <td class="num">68.58</td>
      <td class="num">2.35</td>
      <td class="num">73.8</td>
      <td class="num">165.2</td>
    </tr>
  </tbody>
</table>

<div class="figure">
  <img src="{fig_p4}" alt="Phase 4 multi-lane comparison" style="width: 88%; height: auto;" />
  <div class="caption"><strong>Figure 2.</strong> Phase 4 3-lane MOBIL benchmark (5 paired seeds, dots show individual seeds). Plain Cloud Look-Ahead clearly beats human driving and eliminates hard braking at 10% AV, whereas Resilient Cloud exhibits high variance caused by lane-change churn on 3 of 10 runs.</div>
</div>

<p>
  <strong>Why the ranking flipped on 3 lanes:</strong> Under natural MOBIL lane changing near free flow (69–72 km/h), plain Cloud Look-Ahead smoothed all three lanes so effectively that adjacent drivers had little incentive to switch lanes—dropping natural cut-ins from 10.4 (human) to 0.2 per run at 10% AV and eliminating hard braking altogether (0.0). Resilient Cloud matched Cloud Look-Ahead on 7 of 10 quiet runs, but on 3 runs its cut-in detector fired and briefly changed AV speed/spacing, which created speed differentials that prompted neighboring MOBIL drivers to weave—setting off a feedback loop of up to 165.2 cut-ins and 73.8 hard brakes per run. This is a critical lesson: a defensive heuristic tuned for forced 1D cut-ins can backfire when drivers react in closed loop across multiple lanes.
</p>

<h2>6. Adversarial Stress Test: Fake Slowdown Alerts vs. Physical Brake-Checks</h2>
<p>
  Cloud Look-Ahead relies on speed reports from downstream vehicles. To test vulnerability to untrustworthy data, we ran <strong>7,020 simulations</strong> (30 paired seeds, 100-car loop, &tau;<sub>cloud</sub> = 2 s, 0 collisions) with 0–5 evenly spaced attacking cars executing either (a) <em>fake slowdown alerts</em> (reporting 0 m/s to the cloud while driving normally) or (b) <em>fake alerts + physical brake-checks</em>. We compare the undefended mean against median aggregation and a <strong>k-of-N consensus filter</strong> (<em>k</em> = 3 agreeing vehicles within 3 m/s).
</p>

<table>
  <thead>
    <tr>
      <th>Attack Scenario (5% AV, Cloud Look-Ahead, 30 seeds)</th>
      <th class="num">Attackers</th>
      <th class="num">Undefended (Mean)</th>
      <th class="num">Median</th>
      <th class="num">Consensus (<em>k</em>=3)</th>
      <th class="num">Hard Brakes (Cons.)</th>
    </tr>
  </thead>
  <tbody>
    <tr>
      <td>Clean baseline (no attack)</td>
      <td class="num">0</td>
      <td class="num">1,866.2 &plusmn; 31.6</td>
      <td class="num">1,889.1 &plusmn; 28.2</td>
      <td class="num">1,856.3 &plusmn; 34.6</td>
      <td class="num">0.0</td>
    </tr>
    <tr>
      <td>Fake slowdown alerts (0 m/s spoof)</td>
      <td class="num">1</td>
      <td class="num">1,817.2 &plusmn; 23.0</td>
      <td class="num">1,892.2 &plusmn; 27.8</td>
      <td class="num">1,866.6 &plusmn; 32.0</td>
      <td class="num">0.0</td>
    </tr>
    <tr class="highlight">
      <td>Fake slowdown alerts (0 m/s spoof)</td>
      <td class="num">5</td>
      <td class="num">1,502.7 &plusmn; 10.1</td>
      <td class="num">1,898.4 &plusmn; 23.7</td>
      <td class="num">1,876.9 &plusmn; 28.3</td>
      <td class="num">0.0</td>
    </tr>
    <tr>
      <td>Fake alerts + physical brake-checks</td>
      <td class="num">1</td>
      <td class="num">1,162.9 &plusmn; 73.6</td>
      <td class="num">1,160.8 &plusmn; 84.1</td>
      <td class="num">1,144.5 &plusmn; 60.5</td>
      <td class="num">117.8</td>
    </tr>
    <tr>
      <td>Fake alerts + physical brake-checks</td>
      <td class="num">5</td>
      <td class="num">1,012.6 &plusmn; 22.7</td>
      <td class="num">1,037.5 &plusmn; 21.8</td>
      <td class="num">1,004.6 &plusmn; 15.7</td>
      <td class="num">164.3</td>
    </tr>
  </tbody>
</table>

<div class="figure">
  <img src="{fig_adv}" alt="Adversarial fake alerts vs consensus defense" style="width: 56%; height: auto;" />
  <div class="caption"><strong>Figure 3.</strong> Adversarial stress test (30 paired seeds, mean &plusmn; 95% CI). Pure fake slowdown alerts degrade undefended Cloud Look-Ahead by 363.5 veh/hr at 5 attackers, whereas median and consensus (<em>k</em>=3) defenses block them completely. Physical brake-checks create real jams that no data filter can remove.</div>
</div>

<!-- ==================== PAGE 4 ==================== -->
<h2>7. Interactive Visualizer, Packaging, and Reproducibility</h2>
<p>
  To make the dynamics tangible without running Python locally, we built an interactive browser simulator hosted on GitHub Pages at <a href="https://duckymaster546.github.io/phantom-jams-405/">duckymaster546.github.io/phantom-jams-405</a>. It renders the 100-car loop colored by speed, outlines AVs, draws a scrolling space-time diagram, and lets users toggle controllers, AV share, cloud latency, cut-ins, fake-alert spoofing, and consensus filtering in real time while tracking live throughput, speed spread, hard brakes, and cut-ins.
</p>
<p>
  Every experiment in this paper is reproducible from the versioned repository (<a href="https://github.com/DuckyMaster546/phantom-jams-405">github.com/DuckyMaster546/phantom-jams-405</a>), backed by <strong>146 automated unit and rigor tests</strong> (<code>pytest -q</code>) running in GitHub Actions CI and a lightweight container image published to GitHub Packages (<code>ghcr.io/duckymaster546/phantom-jams-405:latest</code>) under the Apache 2.0 license.
</p>

<h2>8. Honest Limitations and Future Work</h2>
<p>
  We explicitly document where our models simplify real highways so results are not overstated:
</p>
<ul>
  <li><strong>PeMS empirical coverage (Phase 1):</strong> District 7 I-405 Sepulveda Pass and LA County US-101 were effectively offline during Nov–Dec 2026 (95–100% imputed). Five-minute station averages and multi-mile spacing between working loops hide short-lived stop-and-go waves; higher-resolution probe trajectories (e.g., I-24 MOTION or 30-second raw loop feeds) are needed for empirical wave validation.</li>
  <li><strong>1D closed-loop simplifications (Phases 2–3):</strong> Phases 2 and 3 use a periodic 1D ring with no ramps, grades, or exits, and model cut-ins as instant gap teleports rather than continuous two-lane merges. Downstream speed advisories have delay &tau;<sub>cloud</sub> but no sensor noise or packet loss.</li>
  <li><strong>Multi-lane regime and sample size (Phase 4):</strong> The 3-lane benchmark is still a periodic ring with the optional on-ramp disabled and runs near free flow (69–72 km/h) rather than deep stop-and-go congestion. AVs never change lanes, and only 5 paired seeds were run, leaving wide CIs for Resilient Cloud. Diagnosing and damping the Resilient Cloud churn trigger—and testing congested 3-lane ramps—is our top next step.</li>
  <li><strong>Adversarial attacker geometry:</strong> Attacking vehicles were spaced evenly around the loop, so usually only 1–2 spoofers fell inside any single look-ahead window. Coordinated attackers bunched in a single platoon could still outvote a <em>k</em> = 3 consensus filter; testing clustered Sybil/colluding attackers and erratic driving aimed at bilateral control remains open work.</li>
</ul>

<h2>9. Conclusion</h2>
<p>
  Returning to our main research question: <strong>yes, a small share of self-driving cars (5–10%) can still smooth highway traffic under delayed or fake alerts and natural lane changes, but only if the controller and data pipeline are designed for real-world failure modes.</strong> Simple cloud look-ahead handles moderate communication lag (up to 10 s) and beats human drivers on a 3-lane MOBIL highway, while a lightweight <em>k</em> = 3 consensus filter neutralizes fake slowdown reports. Yet three hard boundaries remain: (1) roadside sensor feeds like PeMS can be silently offline and imputed, (2) defensive cut-in heuristics that help against forced 1D merges can trigger lane-change churn on 3-lane roads, and (3) software consensus cannot fix physical brake-checking. Designing multi-lane controllers that adapt gracefully across both congested cut-in regimes and free-flowing weaving traffic—without relying on fragile infrastructure—is the central challenge ahead.
</p>

<h2>References</h2>
<ol class="refs">
  <li>Y. Sugiyama, M. Fukui, M. Kikuchi, K. Hasebe, A. Nakayama, K. Nishinari, S. Tadaki, and S. Yukawa, "Traffic jams without bottlenecks&mdash;experimental evidence for the physical mechanism of the formation of a jam," <em>New Journal of Physics</em>, vol. 10, 033001, 2008. <a href="https://iopscience.iop.org/article/10.1088/1367-2630/10/3/033001">doi:10.1088/1367-2630/10/3/033001</a></li>
  <li>B. K. P. Horn, "Suppressing Traffic Flow Instabilities," <em>16th IEEE International Conference on Intelligent Transportation Systems (ITSC)</em>, The Hague, Oct. 2013. <a href="https://people.csail.mit.edu/bkph/articles/Suppressing_Traffic_Flow%20Instabilities_IEEE_ITS_2013.pdf">Author PDF</a></li>
  <li>B. K. P. Horn and L. Wang, "Wave Equation of Suppressed Traffic Flow Instabilities," <em>IEEE Transactions on Intelligent Transportation Systems</em>, vol. 19, no. 9, pp. 2955–2964, 2018.</li>
  <li>R. E. Stern, S. Cui, M. L. Delle Monache, R. Bhadani, M. Bunting, M. Churchill, N. Hamilton, R. Haulcy, H. Pohlmann, F. Wu, B. Piccoli, B. Seibold, J. Sprinkle, and D. B. Work, "Dissipation of stop-and-go waves via control of autonomous vehicles: Field experiments," <em>Transportation Research Part C</em>, vol. 89, pp. 205–221, 2018. <a href="https://arxiv.org/abs/1705.01693">arXiv:1705.01693</a></li>
  <li>J. W. Lee, H. Wang, K. Jang, A. Hayat, M. Bunting, et al. (CIRCLES Consortium), "Traffic Control via Connected and Automated Vehicles: An Open-Road Field Experiment with 100 CAVs," <em>IEEE Control Systems</em>, 2024. <a href="https://arxiv.org/abs/2402.17043">arXiv:2402.17043</a></li>
  <li>M. Ameli, S. McQuade, J. W. Lee, et al., "Designing, simulating, and performing the 100-AV field test for the CIRCLES consortium," 2024. <a href="https://arxiv.org/abs/2404.15533">arXiv:2404.15533</a></li>
  <li>M. Coscoy, Z. Zhou, S. Z. Zhao, H. Wei, A. Magtoto, J. Liu, R. Song, W. Zimmer, Z. Huang, C. Tang, B. Zhou, and J. Ma, "MDrive: Benchmarking Closed-Loop Cooperative Driving for End-to-End Multi-agent Systems," 2026. <a href="https://arxiv.org/abs/2605.10904">arXiv:2605.10904</a></li>
  <li>S. Z. Zhao, H. Zhang, Z. Li, J. Peng, A. Chui, Z. Zhou, Z. Meng, H. Xiang, Z. Huang, F. Wang, R. Tian, C. Xu, B. Zhou, and J. Ma, "QuantV2X: A Fully Quantized Multi-Agent System for Cooperative Perception," 2025 (ECCV 2026). <a href="https://arxiv.org/abs/2509.03704">arXiv:2509.03704</a></li>
  <li>Y. Liu, Z. Peng, X. Cui, and B. Zhou, "Adv-BMT: Bidirectional Motion Transformer for Safety-Critical Traffic Scenario Generation," <em>NeurIPS</em>, 2025. <a href="https://arxiv.org/abs/2506.09485">arXiv:2506.09485</a></li>
  <li>W. Chang, C. Tang, et al., "Editing Driver Character: Socially-Controllable Behavior Generation for Autonomous Driving," 2023. <a href="https://arxiv.org/abs/2303.13830">arXiv:2303.13830</a></li>
  <li>D. Zhu, S. Oh, R. Huang, Z. Huang, J. Ma, and C. Tang, "SCAPE: Scenario-Conditioned Simulation-Augmented Policy Evaluation," <em>CoRL</em>, 2026. <a href="https://arxiv.org/abs/2608.19425">arXiv:2608.19425</a></li>
</ol>

</body>
</html>
"""


def main() -> None:
    PAPER_DIR.mkdir(parents=True, exist_ok=True)
    html = build_html()
    HTML_OUT.write_text(html, encoding="utf-8")

    chrome = shutil.which("google-chrome") or shutil.which("chromium") or shutil.which("chromium-browser")
    if not chrome:
        raise RuntimeError("No Chrome/Chromium binary found to render PDF.")

    cmd = [
        chrome,
        "--headless=new",
        "--disable-gpu",
        "--no-sandbox",
        "--no-pdf-header-footer",
        f"--print-to-pdf={PDF_OUT}",
        HTML_OUT.as_uri(),
    ]
    res = subprocess.run(cmd, capture_output=True, text=True, check=False)
    if res.returncode != 0 or not PDF_OUT.exists():
        raise RuntimeError(f"PDF build failed (rc={res.returncode}): {res.stderr}")
    print(f"Built {PDF_OUT} ({PDF_OUT.stat().st_size:,} bytes)")


if __name__ == "__main__":
    main()
