# Model Predictive Path Tracking Controller for Ground Vehicles

MATLAB/Simulink implementation, theoretical audit, and closed-loop stability analysis for the article titled *"MPC-Based Path Tracking Controller Design for Autonomous Ground Vehicles"*.

# MPC-Based Path Tracking Controller for Autonomous Ground Vehicles 🚗

This repository contains the **MATLAB/Simulink** implementation, stability analysis, and critical theoretical review of a **50 Hz Model Predictive Control (MPC)** lateral path tracking controller for Autonomous Ground Vehicles (AGVs). Developed as part of the **KOM518E (Model Predictive Control)** graduate course at Istanbul Technical University (İTÜ), the project couples a continuous 3-DOF single-track vehicle plant with a discrete receding-horizon MPC controller over Double Lane Change (DLC) maneuvers.

Unlike reactive classical controllers (e.g., PID) that suffer from phase lag at high speeds, the implemented controller leverages a $1.0\text{ s}$ receding reference preview ($P = 50$) to apply anticipatory steering while balancing tracking accuracy, actuator effort, and shortest-path smoothness.

## 📄 Reference Article

This project is based on the control framework and vehicle model presented in the following research paper:

> **Title:** MPC-Based Path Tracking Controller Design for Autonomous Ground Vehicles  
> **Authors:** Chen Shen, Hongyan Guo, Feng Liu, Hong Chen  
> **Venue:** *Proceedings of the 36th Chinese Control Conference (CCC)*, Dalian, China, 2017

## ⚙️ System Dynamics & MPC Formulation

The vehicle's lateral motion is modeled by combining planar kinematics with a 2-DOF linear bicycle model under small-angle assumptions. The state vector is $x = [y,\; \psi,\; \beta,\; r]^T$ (lateral position, yaw angle, sideslip angle, and yaw rate), with front steering angle $u = \delta_f$ as the control input and $Y = y$ as the tracked output:

- **Kinematics:** $\dot{x} = v_x, \quad \dot{y} = v_x(\psi + \beta), \quad \dot{\psi} = r$
- **Lateral Force & Yaw Moment:**
  $$m v_x (\dot{\beta} + r) = F_{yf} + F_{yr}, \qquad I_z \dot{r} = a F_{yf} - b F_{yr}$$
- **Linear Tire Model:** $F_{yi} = 2 C_i \alpha_i \quad (i \in \{f, r\})$, where $\alpha_f = \beta + \frac{a r}{v_x} - \delta_f$ and $\alpha_r = \beta - \frac{b r}{v_x}$.

The resulting continuous-time state-space matrices $A(v_x), B(v_x)$ depend explicitly on longitudinal velocity $v_x$ (via $1/v_x$ and $1/v_x^2$). At each $50\text{ Hz}$ discrete step ($T_s = 0.02\text{ s}$), the controller:
1. Extracts a $P$-step local reference horizon $R_{\text{hor}}(k+1)$ using **two-point search and 1st-order Lagrange interpolation** over a $C^2$-continuous 5th-order minimum-jerk DLC road map.
2. Constructs the speed-dependent discrete model $(A_c, B_c)$ and batch prediction matrices $(S_x, S_u)$ online using the sampled vehicle velocity $v_x(k)$.
3. Minimizes the unconstrained multi-objective quadratic cost function:
   $$J = \sum_{i=1}^{P} \Gamma_{y,i} \Vert{}y(k+i) - r(k+i)\Vert{}^2 + \sum_{i=1}^{M} \Gamma_{u,i} \Vert{}\delta_f(k+i-1)\Vert{}^2 + \sum_{i=1}^{P-1} \Gamma_{e,i} \Delta y(k+i)^2$$
4. Solves the strictly convex problem ($H \succ 0$) analytically in closed form and applies only the first steering move (receding horizon):
   $$\delta_{\text{seq}} = H^{-1}\!\left(S_u^T Q_y E_p - S_u^T Q_e S_x x(k)\right), \qquad \delta_f^*(k) = \delta_{\text{seq}}(1)$$

## 🔍 Critical Review of Flaws in the Reference Paper

A rigorous mathematical audit of Shen et al. (2017) revealed several algebraic and modeling flaws that were identified and addressed in this repository:

| Paper Section | Identified Flaw | Technical Impact & Correction |
| :--- | :--- | :--- |
| **Sec. 3.3 (Eq. 21 & Fig. 4)** | Closed-loop matrix writes $M$ instead of $M^{-1}$, omits receding-horizon selector $e_1^T = [1, 0, \dots, 0]$, and has incompatible matrix dimensions ($B_c S_x M N$). | Formula is dimensionally invalid as printed. Reformulated properly via $A_{cl} = A_c - B_c K_x$ with Schur stability criterion $\rho(A_{cl}) < 1$. |
| **Sec. 3.4 (Eq. 8 vs. 22–26)** | Assumes $(C_c B_c)^{-1}$ exists for deadbeat static-error proof, yet Euler discretization gives $C_c B_c = T_s C B = 0$ identically. | Makes $S_u^{-1}$ and $(C_c B_c)^{-1}$ singular/undefined under Euler; exact ZOH discretization is required for $C_c B_c \neq 0$. |
| **Sec. 3.4 (Eq. 19, 22–23)** | Incorrectly distributes matrix inverse over a sum: $(I + S_e^T S_e)^{-1} \neq I + (S_e^T S_e)^{-1}$. Furthermore, the last row of $S_e$ (`[0 ... 0 1]`) penalizes $y(k+P)^2$. | Zero-error proof is algebraically invalid, and the biased $S_e$ row induces offset when $\Gamma_e > 0$. Replaced with an unbiased $(P-1)\times P$ difference matrix. |
| **Architecture & Constraints** | Fig. 3 routes vehicle lateral position $y(k)$ into the inner steering motor loop; steering bounds are mentioned in text but omitted from Eq. (17). | Physically, the inner loop feeds back actual steering angle $\delta_{f,\text{act}}$. Unconstrained analytical solve achieves fast execution but lacks hard actuator/slip limits. |

## 📊 Simulation Results

The closed-loop system is implemented in Simulink using the **Vehicle Body 3DOF Single Track** block (`ode4`, fixed step $0.005\text{ s}$) coupled to $50\text{ Hz}$ Zero-Order Hold (ZOH) samplers.

#### Vehicle & Controller Parameters
- **Mass ($m$) / Yaw Inertia ($I_z$):** $1723\text{ kg}$ / $4175\text{ kg}\cdot\text{m}^2$
- **CoG to Axle Distances ($a$ / $b$):** $1.232\text{ m}$ / $1.468\text{ m}$
- **Cornering Stiffness ($C_f$ / $C_r$, per wheel):** $-66.9\text{ kN/rad}$ / $-62.7\text{ kN/rad}$ (mapped to positive per-axle $C_{y,f} = 133.8\text{ kN/rad}$, $C_{y,r} = 125.4\text{ kN/rad}$ in Simulink)
- **Sampling Rate & Horizons:** $f_s = 50\text{ Hz}$ ($T_s = 0.02\text{ s}$), $P = 50$ ($1.0\text{ s}$), $M = 10$ ($0.2\text{ s}$)
- **Cost Weights:** $\Gamma_y = 1.0\,I_{50}$, $\Gamma_u = 3.0\,I_{10}$, $\Gamma_e = 1.5\,I_{49}$
- **Reference Maneuver:** Parametric $C^2$ minimum-jerk DLC ($Y_{\text{offset}} = 3.7\text{ m}$, $L_{\text{entry}} = L_{\text{exit}} = 45\text{ m}$)
- **Tested Conditions:** $v_x \in \{60,\; 90\}\text{ km/h}$, road friction $\mu \in \{0.9,\; 0.6\}$

#### Key Observations
- **Nominal Baseline ($60\text{ km/h},\; \mu = 0.9$):** Tightly tracks the $3.7\text{ m}$ DLC with $\text{RMS } e_y = 0.019\text{ m}$, $\max \vert{}e_y\vert{} = 0.047\text{ m}$, smooth yaw response ($\vert{}\psi\vert{} \approx 8.7^\circ$, $\vert{}r\vert{} \approx 9.5^\circ/\text{s}$), minimal sideslip ($\vert{}\beta\vert{} \approx 0.21^\circ$), and modest steering effort ($\vert{}\delta_f\vert{} \approx 1.5^\circ$).
- **High-Speed / Reduced- $\mu$ ($90\text{ km/h},\; \mu = 0.6$):** Sideslip and steering effort increase substantially ($\vert{}\beta\vert{} \approx 1.6^\circ$, $\vert{}r\vert{} \approx 15^\circ/\text{s}$, $\vert{}\delta_f\vert{} \approx 2.0^\circ$) with underdamped return-lane behavior. Because the Simulink 3DOF block scales cornering stiffness linearly with $\mu$ rather than enforcing hard nonlinear tire saturation ($\vert{}F_y\vert{} \le \mu F_z$), it remains more damped than the paper's veDYNA co-simulation.
- **Closed-Loop Pole Migration (`stability_analysis.m`):** For a fixed gain designed at $60\text{ km/h}$, closed-loop poles remain inside the unit circle at nominal speeds ($\rho = 0.9456$ at $60\text{ km/h}$, $\rho = 0.9713$ at $90\text{ km/h}$) but migrate outside $\vert{}z\vert{} = 1$ at extreme speeds ($\rho = 1.0020$ at $200\text{ km/h}$).

![Simulink Architecture](assets/simulink_architecture.png)

*Figure 1: Hybrid 50 Hz Simulink closed-loop architecture (Vehicle Body 3DOF plant, inertial state reconstruction, ZOH discretization, local reference preview, and online analytical MPC).*

![Baseline Simulation Results](assets/results_60kmh_mu09.png)

*Figure 2: Closed-loop DLC tracking performance and vehicle states (vₓ, Y, ψ, β, r, δf) at 60 km/h, μ = 0.9.*

![Pole Migration Analysis](assets/pole_migration.png)

*Figure 3: Discrete-time closed-loop eigenvalue distribution and speed-induced pole migration across the unit circle |z| = 1.*

## 🚀 Future Work

- **Horizon & Sampling Frequency Sensitivity:** Test the controller across different prediction/control horizons ($P$, $M$) and sampling rates ($f_s$) to evaluate the trade-off between tracking accuracy, steering smoothness, and real-time computation load.
- **ZOH Discretization:** Replace the current Forward Euler discretization ($A_c = I + T_s A$, $B_c = T_s B$) in the MPC solver with exact Zero-Order Hold (ZOH) discretization of $(A, B, C)$ to preserve inter-sample coupling and improve numerical stability, especially at low speeds.
- **Integral Action:** Add integral action (e.g., incremental steering $\Delta \delta_f$ formulation) to eliminate steady-state lateral tracking offset under persistent crosswinds or constant-curvature turns. Which means that augment state space formulation. It is preferred to preserve the analytical solvability of the MPC optimization problem.
- **Nonlinear Tire & Road Model:** Incorporate a nonlinear tire model (such as Pacejka Magic Formula) with friction-bounded lateral force limits ($|F_y| \le \mu F_z$).
- **Double-Track Vehicle Model:** Upgrade the single-track (bicycle) plant to a higher-fidelity double-track (four-wheel) vehicle dynamics model to account for lateral load transfer.

## 📂 Repository Structure

```text
├── init_mpc_baseline.m            # Vehicle parameters, C² DLC road map, and MPC weight matrices
├── mpc_path_tracking.slx          # Simulink 50 Hz hybrid closed-loop simulation model
├── plot_mpc_results.m             # Post-processing script (StopFcn): metrics, X-Y path, and state plots
├── stability_analysis.m           # Closed-loop pole-zero & unit-circle migration analysis
├── presentation/                  # Course presentation slides (ITU KOM518E)
└── assets/                        # Architecture and simulation result figures
