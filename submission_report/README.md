# MTE 544 Final Exam: Report Working Draft

**Family name, First name:** Sabahi-Pourkashani, Camron &nbsp;&nbsp; **Student ID:** 21009799

> Working draft. It gets formatted into the final PDF later. Anything inside a `> ⚠️` box, a 📝 prompt, or a blank `____` still needs filling in.
> Sources: [README.md §4.1](../README.md#41-report-format) (format) and [rubrics.md](../rubrics.md) (marking).

---

## 0. Status at a glance

### Required report items: exactly 3 figures and 2 tables

| # | Item | Report section | Data source | File | Status |
|---|---|---|---|---|:---:|
| Eq. | Inverse kinematics, wheel order + geometry | §1 | `kinematics.py` | (typed below) | ☐ |
| Fig. 1 | Forward and lateral trajectories, GT vs wheel odom (2 subplots) | §1 | `eval.csv` × 2 trials | `figures/fig1_forward_lateral.png` | ☑ |
| Tab. 1 | Two PF parameters: default vs alternative | §2 | `particle_filter.py` / `localization.py` | (table below) | ☑ |
| Fig. 2 | Odom-only vs default PF: (a) Goal A, (b) Goal B; estimate + GT | §3 | `eval.csv` × 4 trials | `figures/fig2_goalA_goalB.png` | ☑ |
| Fig. 3 | Position error vs time, Goal B: default PF, PF-P1, PF-P2 | §3 | `eval.csv` × 3 trials | `figures/fig3_goalB_error.png` | ☑ |
| Tab. 2 | Six trials: mean/max error, goal reached, collision | §3 | `plot_eval.py` printout | (table below) | ☑ |

### Discussion word budget (−1 mark per section over its limit)

| Section | Limit | Current count |
|---|---:|---:|
| §1 Kinematics | 100 | 0 |
| §2 PF parameters (both parameters together) | 100 | 0 |
| §3 Localization and navigation | 150 | 0 |
| §4 Integrated system | 100 | 0 |

### Hard format rules
- ≤ **3 pages** total (−1 per extra page) · US Letter · ≥ **10 pt** · ≥ **0.75 in** margins on all sides
- Name + student ID at the top of page 1 · **no title page**
- Equations **typed** · PDF must be **text-searchable** (−2 if not)
- On every trajectory plot: **start and goal marked**, axes with units, legend, caption · **same axis scales** for comparable trajectory plots
- Report **every** trial, failures included · no raw CSVs, no code listings, no A*/PID/PF theory

---

## 1. Mecanum kinematics and motion (Part 1)

### Inverse kinematics (transcribed from [kinematics.py](../kinematics.py#L21-L39))
> ⚠️ Check this against your derivation and the robot model in the handout (Appendix A) before submitting.

$$
\begin{bmatrix}\omega_{FL}\\ \omega_{FR}\\ \omega_{RL}\\ \omega_{RR}\end{bmatrix}
= \frac{1}{r}
\begin{bmatrix}
1 & -1 & -(l_x+l_y)\\
1 & \phantom{-}1 & \phantom{-}(l_x+l_y)\\
1 & \phantom{-}1 & -(l_x+l_y)\\
1 & -1 & \phantom{-}(l_x+l_y)
\end{bmatrix}
\begin{bmatrix}v_x\\ v_y\\ \omega\end{bmatrix}
$$

- **Wheel order:** FL, FR, RL, RR. Roller angles γ = [−π/4, +π/4, +π/4, −π/4].
- **Geometry:** wheel radius $r = 0.05$ m; $l_x = 0.10$ m and $l_y = 0.10$ m are the longitudinal and lateral distances from the body centre to each wheel contact point.
- **Body twist:** $(v_x, v_y, \omega)$ in the robot frame (x forward, y left, ω counter-clockwise).
- **Saturation:** if $\max_i|\omega_i| > 12$ rad/s, all four wheels are scaled by the same factor $12/\max_i|\omega_i|$, so the direction of motion is kept.

### Trial record (same start pose, same speed magnitude, same duration)

| Trial | Command | Speed magnitude | Duration (s) | Start pose (x, y, θ) | CSV |
|---|---|---|---|---|---|
| Forward | `vx` (teleop `w`) | 0.25 m/s | 30.3 (log 30.7) | (−3.5, −3.0, 1.5708) | `forward_vel_test/eval.csv` |
| Lateral | `vy` (teleop `d`, strafe right) | 0.25 m/s | 30.3 (log 33.0) | (−3.5, −3.0, 1.5708) | `strafe_vel_test/eval.csv` |

| Result | Forward | Lateral |
|---|---|---|
| GT distance travelled (m) | 7.588 | 6.970 |
| Odometry distance (m) | 7.550 (−0.5 %) | 7.549 (+8.3 %) |
| Mean odometry position error (m) | 0.025 | 0.361 |
| Max odometry position error (m) | 0.049 | 0.919 |
| Final odometry position error (m) | 0.049 (0.6 % of distance) | 0.916 (13.1 % of distance) |
| Mean / max odometry heading error (rad) | 0.005 / 0.009 | 0.080 / 0.175 |
| GT heading change (rad) | 0.000 | +0.183 (10.5°) |

> Re-recorded in the empty world (`ros2 launch sim/sim.launch.py world_name:=empty`). Errors are the "odometry" lines of `plot_eval.py`, whole log. Both motions last 30.34 s. The lateral log includes about 2.6 s at rest before the motion, which slightly lowers its mean error, so use the final error for the main comparison.
> A short version of this table is inside Figure 1 in the report (under the plots), so it doesn't count as a third numbered table. Cite it as "Fig. 1".

### Figure 1
![Figure 1](figures/fig1_forward_lateral.png)

**Figure 1:** Ground-truth (solid) and wheel-odometry (dashed) trajectories for (a) forward motion and (b) lateral motion, both commanded at 0.25 m/s for 30.3 s from the spawn pose (−3.5, −3.0, π/2) in an obstacle-free world. Start ○, end ×. Same axis scales in both subplots.

### Discussion (max 100 words)
📝 How did you verify the inverse kinematics? · Which motion had the larger odometry error, if any? · What could explain the difference or similarity?

____

---

## 2. Particle-filter parameter choices (Part 2)

### Table 1
> Pick **two different categories**. Change **one parameter at a time**; everything else stays at its default. Do **not** change the planner's `laser_sig`.

| Category | Parameter | Default | Alternative tested |
|---|---|---|---|
| Particle Representation | num_particles | 500 | 50 |
| Measurement Model | PF `laser_sig` (m) | 0.1 | 0.5 |

<details open><summary>Default values in the code (for reference)</summary>

| Category | Parameter | Default | Where it is set |
|---|---|---|---|
| Particle representation | `num_particles` | 500 | `localization.py:34` |
| Motion uncertainty | `alpha_trans` / `alpha_rot` / `alpha_rot_to_trans` / `alpha_trans_to_rot` | 0.10 / 0.10 / 0.02 / 0.05 | `particle_filter.py:19` |
| Measurement model | `z_hit` / `z_rand` | 0.90 / 0.10 | `particle_filter.py:20` |
| Measurement model | PF `laser_sig` | 0.1 | `localization.py:57` |
| Resampling | `resample_neff_ratio` | 0.5 | `particle_filter.py:21` |

</details>

### Discussion (max 100 words, both parameters together)
📝 What does each parameter affect within the PF? · Why did you choose these alternative values? · What effect did you expect on localization?

____

---

## 3. Localization and navigation results (Part 2)

### Goals and trial record
| Goal | Description | Coordinates (x, y) |
|---|---|---|
| A | Through the **upper doorway** of the first dividing wall | (−0.10, 0.10) |
| B | Longer route through **both** dividing walls | (3.90, 2.10) |

| Trial ID | Goal | Configuration | CSV (`eval.csv`, renamed) | Notes |
|---|---|---|---|---|
| T1 | A | Odometry only (`rawSensors`) | `rawSensors/A/eval.csv` | robot stopped, GT 0.25 m short |
| T2 | A | Default PF | `default_pf/A/eval.csv` | reached |
| T3 | B | Odometry only (`rawSensors`) | `rawSensors/B/eval.csv` | grazed divider_2a ~134 s, pinned on u_top ~179 s, stopped manually |
| T4 | B | Default PF | `default_pf/B/eval.csv` | reached |
| T5 | B | PF: `num_particles` = 50 | `pf_numPart_50/eval.csv` | reached |
| T6 | B | PF: `laser_sig` = 0.5 | `pf_lasersig_05/eval.csv` | reached. Replaces the earlier `z_hit` = 0.6 run (`pf_zhit_06/`, kept as a spare, not in the report) |

### Figure 2
![Figure 2](figures/fig2_goalA_goalB.png)

**Figure 2:** Estimated (dashed) and ground-truth (solid) trajectories for odometry-only (orange) and default-PF (blue) localization: (a) Goal A, (b) Goal B. Start ○, goal ★, final GT pose ×. Same axis scales.

### Figure 3
![Figure 3](figures/fig3_goalB_error.png)

**Figure 3:** Euclidean position error against elapsed simulation time for Goal B: default PF, PF with `num_particles` = 50, and PF with `laser_sig` = 0.5 m.

### Table 2
| Goal | Localization configuration | Mean position error (m) | Maximum position error (m) | Goal reached (Y/N) | Collision (Y/N) |
|---|---|---|---|---|---|
| A | Odometry only | 0.076 | 0.256 | N ᵃ | N |
| A | Default PF | 0.023 | 0.047 | Y | N |
| B | Odometry only | 0.169 | 0.692 | N ᵇ | Y |
| B | Default PF | 0.022 | 0.059 | Y | N |
| B | PF: `num_particles` = 50 | 0.029 | 0.177 | Y | N |
| B | PF: `laser_sig` = 0.5 | 0.017 | 0.034 | Y | N |

*Position error = ‖(x̂, ŷ) − (x_GT, y_GT)‖. Mean and max come from the `plot_eval.py` printout ("localization position error"), whole log. Goal reached = final **GT** position within the 0.1 m threshold.*
*ᵃ Robot believed it arrived (estimate 0.10 m from goal); GT was 0.25 m away. ᵇ Contact with divider_2a, then pinned on the U obstacle 3.4 m from goal; stopped manually.*

<details open><summary>Supporting numbers for the discussion (not in the table)</summary>

| Goal | Config | Log (s) | GT final → goal (m) | Estimate final → goal (m) | Wheel-odom final error in the same run (m) | Min clearance to walls (m) |
|---|---|---:|---:|---:|---:|---:|
| A | Odometry only | 137.7 | 0.254 | 0.098 | 0.258 | 0.36 |
| A | Default PF | 126.4 | 0.075 | 0.097 | 0.296 | 0.27 |
| B | Odometry only | 185.8 | 3.365 | 2.990 | 0.672 | contact |
| B | Default PF | 226.5 | 0.096 | 0.098 | 0.564 | 0.24 |
| B | PF `num_particles` = 50 | 226.7 | 0.084 | 0.103 | 0.565 | 0.25 |
| B | PF `laser_sig` = 0.5 | 232.9 | 0.088 | 0.099 | 0.569 | 0.26 |
| B | *spare:* PF `z_hit` = 0.6 | 226.8 | 0.097 | 0.097 | 0.616 | 0.24 |

- In the PF runs, the wheel odometry logged alongside drifted 0.30 m (A) and 0.56 m (B). The PF kept the error at about 2 cm, a 10–25× reduction.
- Odometry-only error grows with distance: final 0.26 m on A and 0.67 m on B. In Fig. 2 the odometry-only *estimate* (orange dashed) runs along the planned path, while the GT drifts to the right of it. That drift is what put the robot into the walls on B.
- B odometry-only: the error goes past 0.5 m at about 180 s, when the robot is pinned against u_top. The wheels keep turning, so odometry keeps counting about 0.10 m/s while GT speed is about 0.
- Default PF B: minimum N_eff 250 of 500.
- Fig. 3, `num_particles` = 50: the error spikes to 0.177 m right after the first PF update (t ≈ 3 s) and takes about 20 s to settle below 0.05 m (above 0.1 m for 5.2 s). After that it matches the default (0.02–0.03 m), with a few extra bumps (≈0.05 m at 75 s and 86 s). Fewer particles cover the starting spread less well, so it converges more slowly and is noisier, but it still converges.
- Fig. 3, `laser_sig` = 0.5 m: **no degradation, slightly lower error** than the default (mean 0.017 vs 0.022 m, max 0.034 vs 0.059 m, never above 0.1 m). This goes against the expectation (a wider likelihood field should trust the scan less and drift more). Likely reasons:
  - 60 beams are multiplied together, so even with σ = 0.5 m the combined scan likelihood is still narrow, roughly 0.5/√60 ≈ 6 cm.
  - With σ = 0.1 m the combined likelihood is about 1 cm wide, narrower than the 5 cm map cells and the scan noise. The filter is then slightly overconfident: the weight jumps between nearby particles and the estimate jitters, and the first-update spike is larger (0.059 vs 0.030 m).
  - A wider σ averages over more particles, so the estimate is smoother.
  - Single run, so treat the 5 mm mean difference as "no worse" rather than "clearly better".
  - N_eff: min 251 / median 394 (default 250 / 412).
- *Spare run (not in the report):* `z_hit` = 0.6: almost the same as the default (mean 0.021 vs 0.022 m). Its peak is lower (0.038 vs 0.059 m), because each beam is trusted less at the first update, so the estimate jumps less. In a known, static arena the likelihood field already dominates, so lowering `z_hit` changes little.
- All three Goal B PF runs ended with GT within 0.1 m of the goal and had no collision (clearance ≥ 0.24 m). In this case localization was never the limiting factor.
</details>

### Discussion (max 150 words)
📝 Default PF vs odometry-only, for each goal? · Effect of each parameter change, and did it match your expectations? · How did localization performance affect navigation success or failure? (Cite numbers.)

____

---

## 4. Integrated-system discussion (Part 3)
*No figure or table here.*

### Discussion (max 100 words)
📝 Using your results, how do errors in wheel motion or odometry propagate through localization into path execution? · Name one limitation of the integrated system and propose one improvement.

____

---

## Appendix: producing each item (not part of the report)

### Logging one trial
```bash
# terminal 1: sim   terminal 2: decisions.py or teleop_wheels.py   terminal 3:
python3 eval_logger.py                       # start BEFORE the goal / motion; Ctrl-C when done
mv eval.csv submission_report/logs/<trial>_eval.csv     # rename immediately: the next run overwrites it
cp robotPose.csv linear.csv angular.csv wheel_odom.csv submission_report/logs/<trial>/   # optional extras
```

### Checking a trial
```bash
python3 plot_eval.py submission_report/logs/<trial>_eval.csv     # prints mean/max error for Table 2
python3 submission_report/make_report_figures.py                 # rebuilds Fig. 1, Fig. 2 and prints Table 2 (uses plot_eval.py's load/align)
cd submission_report && ~/.local/bin/tectonic report.tex         # rebuild report.pdf
```

### Final submission checklist (deadline **Dec 10, 2026, 5:00 PM**)
| File | Name | LEARN | Crowdmark | Done |
|---|---|:---:|:---:|:---:|
| Report PDF (text-searchable, ≤ 3 pages) | `Sabahi-Pourkashani-Camron-MTE544-Final-Report.pdf` | ✔ | ✔ (identical) | ☐ |
| Code + CSV logs ZIP | `Sabahi-Pourkashani-Camron-MTE544-Final-Code.zip` | ✔ | — | ☐ |
| Video MP4 (screen recording) | `Sabahi-Pourkashani-Camron-MTE544-Final-Video.mp4` | ✔ | — | ☐ |
| Outer ZIP holding all three | `Sabahi-Pourkashani-Camron-21009799.zip` | ✔ | — | ☐ |

- [ ] Code ZIP contains: commented `kinematics.py`, config changes, `arena.pgm` + `arena.yaml`, CSV logs for the forward/lateral tests and all six trials, clearly named
- [ ] Video shows: forward, lateral and rotational motion; one **unedited** Goal B run with the default PF, with Gazebo **and** RViz (localization + planned path) visible
- [ ] Same PDF uploaded to LEARN and Crowdmark
