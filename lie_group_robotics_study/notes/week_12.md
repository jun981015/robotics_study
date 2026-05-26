# Week 12: State Estimation and Pose Graph on Lie Groups

## 1. 학습 목표

- Pose graph optimization을 “SE(3) 위의 multi-variable least squares”로 정식화할 수 있다.
- two-pose residual \(r_{ij} = \log(Z_{ij}^{-1}T_i^{-1}T_j)^\vee\)을 손계산하고 그 의미를 안다.
- 그 residual의 Jacobian \(\partial r / \partial T_i, \partial r/\partial T_j\)이 adjoint를 통해 깔끔하게 떨어진다는 것을 본다.
- Covariance propagation in Lie groups (adjoint with transpose)을 안다.
- 이 모든 도구가 EKF, factor graph SLAM, learned residual training에 그대로 연결된다는 것을 안다.

## 2. Why this matters

이 주차는 우리가 12주 동안 쌓아 올린 모든 도구의 **수렴점**.

- pose는 SE(3) 위의 점 (Week 5).
- velocity / perturbation은 \(\mathfrak{se}(3)\) tangent (Week 6).
- exp/log로 오감 (Week 4, 6).
- adjoint로 frame change (Week 7).
- PoE로 robot kinematics 표현 (Week 8).
- Jacobian으로 미분 (Week 9).
- manifold 위 optimization (Week 10).
- wrench / metric (Week 11).

이 모두가 같이 작동하는 시스템 = **SLAM의 backend / pose graph optimization / sensor fusion on Lie groups**.

핵심 한 줄: **수많은 pose 변수와 measurement constraint를 \(\sum_i \|r_i\|_{\Sigma_i^{-1}}^2\)으로 적고, SE(3) 위의 Gauss-Newton으로 푼다.**

이게 g2o, GTSAM, Ceres, iSAM, factor graph 류 framework의 backend. 또한 imitation learning의 “learned cost function + factor graph” 접근, learned dynamics + SLAM의 hybrid 시스템 모두 이 위에.

## 3. 읽을 범위

- **Modern Robotics**: 거의 안 다룸 (MR는 estimation 약함).
- **Barfoot**: **§8 (Pose Estimation), §9 (Bundle Adjustment / SLAM)** — 이 주차의 메인.
- **Lee**: 안 펴도 된다.

## 4. 핵심 정의

### 정의 1. Pose graph

- **직관**: node = pose \(T_i\), edge = relative pose measurement \(Z_{ij}\).
- **정의**: weighted directed graph \((V, E)\). \(V\)는 pose nodes, \(E\)는 각 edge \((i, j, Z_{ij}, \Sigma_{ij})\).
- **로봇에서의 의미**: SLAM의 backend representation. 각 edge의 \(Z_{ij}\)는 “node \(i\)에서 본 node \(j\)의 측정된 pose” (e.g. ICP 결과, visual odometry).

### 정의 2. Residual on an edge

\[
r_{ij}(T_i, T_j) = \log(Z_{ij}^{-1} T_i^{-1}T_j)^\vee \in \mathbb{R}^6.
\]

- 의미: “measurement \(Z_{ij}\)에 비해 estimate \(T_i^{-1}T_j\)가 얼마나 다른가”의 6-vector.
- residual = 0 ⇔ estimate가 measurement와 정확히 일치.

### 정의 3. Cost function

\[
J(T_1, \ldots, T_N) = \tfrac{1}{2}\sum_{(i,j) \in E} r_{ij}^T \Sigma_{ij}^{-1} r_{ij}.
\]

\(\Sigma_{ij}\)는 measurement uncertainty (6×6 in tangent space).

### 정의 4. State update (retraction)

각 pose는 SE(3) 위에 살므로, optimization update는 tangent space의 perturbation을 exp으로 retract.

\[
T_i \leftarrow T_i \exp((\delta\xi_i)^\wedge), \quad \delta\xi_i \in \mathbb{R}^6.
\]

(right perturbation 컨벤션.)

### 정의 5. Information matrix

\(\Omega = \Sigma^{-1}\) (inverse covariance). large-scale optimization에서 자주 \(\Sigma\)보다 \(\Omega\)를 직접 사용 (sparse 구조).

### 정의 6. Marginal / conditional uncertainty

multi-variable 추정에서 한 변수의 marginal covariance를 Schur complement로. SLAM에서 “지금까지 본 모든 measurement에 condition했을 때 이 pose의 uncertainty”를 표현.

## 5. 핵심 공식

### 공식 1. Residual의 Jacobian (sketch)

\(r_{ij} = \log(Z_{ij}^{-1}T_i^{-1}T_j)^\vee\)을 \(T_i \leftarrow T_i \exp(\delta\xi_i^\wedge)\)에 대해 1차 미분:

\[
r_{ij}(T_i\exp(\delta\xi_i^\wedge), T_j) \approx r_{ij}(T_i, T_j) - J_l^{-1}(r_{ij}) \mathrm{Ad}_{T_j^{-1}T_i} \delta\xi_i,
\]

(\(J_l^{-1}\): inverse left Jacobian of SE(3), Barfoot §7.1.7). 작은 \(r_{ij}\)에서는 \(\approx -\mathrm{Ad}_{T_j^{-1}T_i}\delta\xi_i\).

\(T_j\)에 대한 perturbation도 비슷:

\[
r_{ij}(T_i, T_j\exp(\delta\xi_j^\wedge)) \approx r_{ij}(T_i, T_j) + J_l^{-1}(r_{ij})\delta\xi_j.
\]

작은 residual에서 \(\approx +\delta\xi_j\).

### 공식 2. Gauss-Newton normal equation

전체 state \(\theta = (T_1, \ldots, T_N)\), residual stacking \(r\), Jacobian \(H = \partial r / \partial\theta\):

\[
(H^T \Omega H)\delta\xi = -H^T\Omega r,
\]

where \(\Omega\) is block-diag of all edge information. \(H^T\Omega H\)는 sparse (pose graph 구조).

### 공식 3. Levenberg-Marquardt

\[
(H^T\Omega H + \lambda I)\delta\xi = -H^T\Omega r.
\]

수치 안정성.

### 공식 4. Covariance after marginalization

variable \(\theta_a\)을 marginalize:

\[
\Omega_{aa}' = \Omega_{aa} - \Omega_{ab}\Omega_{bb}^{-1}\Omega_{ba}.
\]

Schur complement.

### 공식 5. EKF on Lie groups (predict, motion model \(\hat T \leftarrow \hat T \exp(\xi^\wedge)\), noise \(\xi \sim \mathcal{N}(\mu, Q)\))

\[
\hat T_+ = \hat T \exp(\mu^\wedge), \quad \Sigma_+ = \Sigma + Q.
\]

(가장 간단한 right-invariant form. 실제는 더 미세.)

update with measurement \(y = h(T)\) (innovation \(\nu = y - h(\hat T)\), Jacobian \(H\)):

\[
K = \Sigma H^T(H\Sigma H^T + R)^{-1}, \quad \hat T \leftarrow \hat T \exp((K\nu)^\wedge), \quad \Sigma \leftarrow (I - KH)\Sigma.
\]

manifold version of standard EKF.

### 공식 6. Frame change of covariance

\(T' = \exp((\mathrm{Ad}_T\xi)^\wedge)T\) form인 left perturbation. covariance:

\[
\Sigma_{\text{left}} = \mathrm{Ad}_T \Sigma_{\text{right}} \mathrm{Ad}_T^T.
\]

같은 uncertainty의 다른 frame 표현.

## 6. 손계산 예제

### 예제 1. Two-pose graph (loop closure)

\(T_1 = I\) (anchor), \(T_2 \in SE(3)\) (unknown). measurement \(Z_{12}\) = “1에서 본 2의 pose”. residual:

\[
r_{12} = \log(Z_{12}^{-1}T_2)^\vee.
\]

(\(T_1 = I\)이므로 \(T_1^{-1}T_2 = T_2\).)

수치: \(Z_{12} = \exp(\xi_z^\wedge)\), \(\xi_z = (0, 0, 0, 1, 0, 0)\) (1 m forward, no rotation). 초기 \(T_2 = I\). residual: \(Z_{12}^{-1}T_2 = Z_{12}^{-1}\). log = \(-\xi_z = (0, 0, 0, -1, 0, 0)\). 즉 “estimate가 measurement에서 -1 m 떨어져 있음”.

update: \(\delta\xi_2 = -r_{12} = (0,0,0,1,0,0)\) (one-step Gauss-Newton, identity Jacobian approx). \(T_2 \leftarrow T_2 \exp(\xi_2^\wedge) = \exp(\xi_z^\wedge) = Z_{12}\). 정확.

### 예제 2. Triangle pose graph

3 poses \(T_1, T_2, T_3\). 측정 \(Z_{12}, Z_{23}, Z_{13}\). residuals 3개.

\(T_1\)을 anchor (고정), 2 unknowns. 6 residuals × 6-d, 12 dimensions of unknown. 정사각 또는 over-determined. Gauss-Newton 한 step.

설계: \(Z_{12} = (I, (1,0,0)), Z_{23} = (I, (1,0,0)), Z_{13} = (I, (2,0,0))\). 이 measurement들이 “3 pose가 일직선 1 m 간격”을 일관되게 가리킴.

초기 \(T_2 = I, T_3 = I\). residuals: \(r_{12} = \log(Z_{12}^{-1}T_2) = -\xi_{z,12}\), \(r_{23} = \log(Z_{23}^{-1}T_2^{-1}T_3) = \log(Z_{23}^{-1}I) = -(1,0,0)\) (translation part), \(r_{13} = \log(Z_{13}^{-1}T_3) = -(2,0,0)\) (translation).

Gauss-Newton 한 step에 \(T_2 \approx \exp((1,0,0)^\wedge_{trans}) = (I, (1,0,0))\), \(T_3 \approx (I, (2,0,0))\) 도달. measurement consistency 만족. (수치적으로 정확한 first-step은 Jacobian 정확 적용 필요 — 여기서는 “1차 근사가 정확한 답에 매우 가까운 큰 그림”까지.)

### 예제 3. Covariance propagation

motion model \(T_+ = T \exp(\xi^\wedge)\), \(\xi \sim \mathcal{N}(0, Q)\). \(T_+\)의 covariance를 right form으로 \(Q\) 자체. left form으로 보려면 \(Q_{\text{left}} = \mathrm{Ad}_T Q \mathrm{Ad}_T^T\).

수치: \(T = (R_z(\pi/2), 0)\), \(Q = \mathrm{diag}(0.01, 0.01, 0.01, 0.04, 0.04, 0.04)\). \(\mathrm{Ad}_T = \begin{bmatrix} R_z(\pi/2) & 0 \\ 0 & R_z(\pi/2)\end{bmatrix}\) (\(p = 0\)).

\(Q_{\text{left}} = \mathrm{Ad}_T Q \mathrm{Ad}_T^T = \begin{bmatrix} R_z Q_\omega R_z^T & 0 \\ 0 & R_z Q_v R_z^T \end{bmatrix}\). diagonal \(Q\)인 경우 (\(Q_\omega = 0.01 I\)), \(R_z Q_\omega R_z^T = 0.01 I\) (identity는 invariant). 변하지 않음.

(만약 \(Q\)가 anisotropic이면 frame change로 covariance가 회전됨. SLAM에서 “world frame vs body frame uncertainty”의 차이.)

### 예제 4. Two-pose Jacobian

\(r_{12} = \log(Z_{12}^{-1}T_1^{-1}T_2)^\vee\)의 \(T_1\)에 대한 Jacobian. small \(r_{12}\) 가정 하에:

\(T_1' = T_1\exp(\delta_1^\wedge)\), \(T_1'^{-1} = \exp(-\delta_1^\wedge)T_1^{-1}\). \(T_1'^{-1}T_2 = \exp(-\delta_1^\wedge)T_1^{-1}T_2 = \exp(-\delta_1^\wedge)\cdot\) (current \(T_1^{-1}T_2\)).

log: 1차 근사 \(\log(\exp(-\delta_1^\wedge)\cdot A) \approx \log A - \mathrm{Ad}_{A^{-1}}\delta_1 \cdot J_l^{-1}(\log A)\) (Barfoot의 left Jacobian 식). small residual에서 \(\approx \log A - \mathrm{Ad}_{A^{-1}}\delta_1\).

여기서 \(A = T_1^{-1}T_2\). \(\mathrm{Ad}_{A^{-1}} = \mathrm{Ad}_{T_2^{-1}T_1}\). 따라서 \(\partial r / \partial \delta_1 \approx -\mathrm{Ad}_{T_2^{-1}T_1}\).

비슷하게 \(\partial r / \partial \delta_2 \approx I\) (또는 \(J_l^{-1}\) 1차 보정).

이 두 Jacobian이 sparse Hessian \(H^T H\)의 block.

### 예제 5. Bundle adjustment one-step

\(N\) camera poses, \(M\) 3D landmark points. observation: 각 카메라가 본 일부 landmark의 픽셀 위치. residual = projection error.

\(N \cdot 6 + M \cdot 3\) unknowns. each observation gives 2 residuals. Hessian matrix는 \((N \cdot 6 + M \cdot 3) \times (\ldots)\), sparse — 각 obs는 한 camera, 한 landmark만 건드림.

Schur complement: \(\theta_b\) = landmarks (많지만 sparse-block), \(\theta_a\) = poses. landmark를 marginalize한 reduced system은 \(N \cdot 6\) 차원, 풀고 backsubstitute. SBA, GTSAM이 다 이 방식.

(자세한 식은 Barfoot §9.)

## 7. 구조적 해석

### (a) Pose graph = factor graph on a Lie group

각 edge = factor (constraint). 각 node = variable (pose ∈ SE(3)). 일반적 factor graph (Dellaert) 패턴에 SE(3)이 들어간 것뿐.

다른 factor: GPS factor (\(T_i\) 위치 제약), IMU preintegration factor, landmark observation factor — 모두 같은 framework.

### (b) Optimization은 manifold 위에서

state space가 \(SE(3)^N\) (또는 + landmark space). update는 tangent space에서 → exp으로 retract. **Week 10 IK의 일반화**.

### (c) Jacobian의 sparse 구조

각 residual은 두 pose만 건드림 → Jacobian의 row는 12개 (or 6+6) entry만 nonzero. Hessian \(H^T H\)도 block-sparse. 큰 SLAM 문제 (수천 pose)도 효율적으로 풀림.

### (d) Adjoint의 등장

residual Jacobian의 form \(\mathrm{Ad}_{T_2^{-1}T_1}\). 즉 **두 pose 사이 변환의 adjoint**. Week 7의 adjoint 개념이 SLAM의 가장 안쪽 행렬 연산.

### (e) Covariance frame matters

\(\Sigma\)을 어느 frame (body / world)에서 정의하는지에 따라 “같은 uncertainty의 다른 행렬 표현”. 두 source의 data를 fuse할 때 frame 정렬 필수. 잘못 fuse하면 information loss.

### (f) Convergence는 quadratic but global 보장 없음

좋은 initialization (e.g. odometry-based incremental)에서 일반적으로 수렴. bad init이면 local minimum 빠질 수 있음. multi-hypothesis, IRLS 등 robustification 필요.

## 8. 로보틱스 응용

### Visual SLAM (ORB-SLAM, VINS-Fusion)

camera pose graph + landmark points. backend = bundle adjustment = SE(3) optimization.

### Lidar SLAM (LIO-SAM, Cartographer)

lidar scans → ICP / NDT → pose graph. backend optimization = SE(3) Gauss-Newton.

### Visual-Inertial Odometry (VIO)

IMU preintegration이 SE(3) factor. camera reprojection factor. tightly-coupled optimization on SE(3).

### Multi-robot SLAM

robot 사이 mutual observation = SE(3) factor. graph도 multi-cluster.

### LiDAR-camera calibration

extrinsic \(T_{LC}\) (lidar → camera frame) = 단일 SE(3) 변수. observations로 residual graph 풀어 추정.

### Manipulation calibration

robot base ↔ camera, gripper ↔ tool 등. AX = XB 류 변환 정렬도 SE(3) Gauss-Newton.

### Learned residual (modern trend)

residual을 “학습된 함수”로 — \(r(T_i, T_j, \theta_{\text{learned}})\). pose graph optimization을 differentiable layer로 쓰고 \(\theta_{\text{learned}}\)을 backprop.

## 9. 수학적 위치: 로봇 개념과 수학 개념의 매핑

| 로봇에서 본 개념 | 수학에서의 이름 | 왜 중요한가 |
|---|---|---|
| pose graph | factor graph on Lie group | 일반 graphical model의 SE(3) 버전 |
| residual \(\log(Z^{-1}T_i^{-1}T_j)^\vee\) | log of group commutator | manifold 위 error의 vector form |
| residual Jacobian | linearization of group map | optimization의 1차 정보 |
| Adjoint in Jacobian | tangent space frame change | Week 7의 직접 응용 |
| sparse Hessian | structure of factor graph | computational tractability |
| covariance \(\mathrm{Ad}\Sigma\mathrm{Ad}^T\) | bilinear form transformation | tangent space의 metric 변환 |

## 10. 미분기하 / 리만기하 연결

### Nonlinear least squares on manifolds

이건 수학적으로 “Riemannian quasi-Newton method”의 한 사례. 일반 이론 (Absil-Mahony-Sepulchre)에서:
- objective \(f: M \to \mathbb{R}\).
- gradient \(\mathrm{grad} f \in TM\) (Riemannian).
- Hessian / Gauss-Newton approximation in tangent space.
- update via retraction.

우리는 retraction = exp 사용. Lie group이라서 정확한 retraction.

### Information geometry connection

probability distribution on Lie groups (Chirikjian 등)의 “information matrix”가 우리의 \(\Omega = \Sigma^{-1}\). Fisher information의 Lie group 버전.

### Differential of log map

\(d(\log)\)의 정확한 form (left/right Jacobian, \(J_l, J_r\) of SE(3)). 본 노트는 식만 인용 (Barfoot §7.1.7):

\[
J_l(\xi) = I + \frac{1-\cos\|\omega\|}{\|\omega\|^2}[\omega] + \frac{\|\omega\|-\sin\|\omega\|}{\|\omega\|^3}[\omega]^2,
\]

(SO(3) case). SE(3)에는 더 복잡한 6×6 form.

### Riemannian optimization의 일반론

modern manifold optimization (geomstats, pymanopt, theseus) framework가 정확히 이 그림 위에. SE(3) factor graph는 가장 자주 등장하는 인스턴스.

## 11. 로봇러닝 연구 연결

- **Learned visual SLAM**: DROID-SLAM, NICE-SLAM 같은 학습-based system도 backend는 bundle adjustment. differentiable SE(3) layer 필요.
- **End-to-end localization**: pose regression network + 학습된 factor graph 결합. e.g. KFNet.
- **Learned IMU preintegration**: IMU noise 모델을 학습. factor graph 잘 fitting.
- **Differentiable Kalman filter on Lie groups**: state \(T\), covariance \(\Sigma\), all differentiable. KalmanNet-style learning.
- **Object pose estimation refinement**: NN coarse pose + Gauss-Newton refinement layer.
- **Multi-robot consensus**: federated SLAM에서 각 robot의 local graph와 cross-robot loop closure를 consistent optimize.
- **Imitation with learned cost**: demonstration trajectory를 학습된 cost로 model, factor graph로 trajectory 생성.
- **RL with belief state on manifold**: POMDP에서 belief가 SE(3) Gaussian. policy가 mean과 covariance를 input.

## 12. 연습문제와 상세 풀이

### 문제 1. Two-pose residual 손계산

\(T_1 = I\), \(T_2 = \exp([\xi_2]^\wedge), \xi_2 = (0, 0, 0.1, 1, 0, 0)\). \(Z_{12} = \exp([\zeta]^\wedge), \zeta = (0, 0, 0, 1, 0, 0)\) (의도된 “1 m forward”). residual \(r_{12}\)를 계산.

**풀이.**
\(T_1^{-1}T_2 = T_2 = \exp([\xi_2]^\wedge)\).

\(Z_{12}^{-1}T_2 = \exp(-[\zeta]^\wedge)\exp([\xi_2]^\wedge)\). small \(\xi_2 - \zeta\) ≈ \((0, 0, 0.1, 0, 0, 0)\) → BCH 1차 근사 \(\approx \exp(([\xi_2 - \zeta])^\wedge + \tfrac{1}{2}[\cdots])\).

1차 근사로 \(r_{12} \approx \xi_2 - \zeta = (0, 0, 0.1, 0, 0, 0)\). 즉 “measurement는 회전 0이라 했지만, estimate는 z회전 0.1 rad” 있음 — 그 만큼이 residual.

(작은 변화이므로 BCH 보정 무시 OK.)

### 문제 2. Residual Jacobian

위 문제에서 \(\partial r_{12}/\partial \delta_2\)을 1차로 계산. \(T_2 \to T_2\exp(\delta_2^\wedge)\), \(\delta_2\) small.

**풀이.**
\(r_{12}(T_2\exp(\delta_2^\wedge)) = \log(Z_{12}^{-1}T_2\exp(\delta_2^\wedge))^\vee\). \(\log(A\exp(B))\) for small \(B\): \(\log A + J_l^{-1}(\log A)\cdot B\) (Barfoot §7.1.7). small \(\log A\)면 \(J_l^{-1} \approx I\). 따라서

\(r_{12} + I\cdot \delta_2 \Rightarrow \partial r/\partial \delta_2 \approx I\).

(\(T_1\)에 대해서는 위에서 본 \(-\mathrm{Ad}_{T_2^{-1}T_1}\) 약식.)

### 문제 3. Covariance frame change

robot이 \(T = (R_z(\pi/4), 0)\) 자세에서 right-form covariance \(\Sigma = \mathrm{diag}(0.001, 0.001, 0.01, 0.04, 0.04, 0.01)\) 가지고 있다 (즉 yaw 회전, x/y forward translation 큰 uncertainty). left form으로 변환.

**풀이.**
\(\mathrm{Ad}_T = \begin{bmatrix} R_z(\pi/4) & 0 \\ 0 & R_z(\pi/4) \end{bmatrix}\). 

\(\mathrm{Ad}_T \Sigma \mathrm{Ad}_T^T\): 회전 block \(R_z(\pi/4)\mathrm{diag}(0.001, 0.001, 0.01)R_z(\pi/4)^T\). \(R_z\)는 z 성분을 invariant로, xy 성분을 회전. xy diag entries는 같음 (0.001) → invariant. z entry (0.01) — invariant. 따라서 회전 부분 unchanged.

병진 block: \(R_z(\pi/4)\mathrm{diag}(0.04, 0.04, 0.01)R_z(\pi/4)^T\). xy diag entries 동일 (0.04) → invariant. z 동일. 역시 unchanged.

전체 \(\Sigma_{\text{left}} = \Sigma\). (uncertainty가 isotropic in xy → frame change에 invariant. anisotropic이면 frame change.)

### 문제 4. 3-pose 일관성

세 측정 \(Z_{12}, Z_{23}, Z_{13}\)이 “정확한 일관성” \(Z_{12}Z_{23} = Z_{13}\)을 만족한다고 가정. 이때 optimal \(T_2, T_3\) (with \(T_1 = I\) anchor)을 직접 적으면?

**풀이.**
\(T_2 = Z_{12}, T_3 = Z_{13}\). 모든 residual = 0. 즉 일관된 measurement는 unique closed-form 답을 줌.

(실제로는 measurement가 noisy → least-squares 풀어 “최선” 답.)

### 문제 5. Schur complement

\(N\) poses, 각 6-d. 그런데 마지막 pose만 관심 있고 나머지 marginalize. 결과 Hessian 크기는?

**풀이.**
원래 \(6N \times 6N\). marginalize \((N-1)\) poses → \(6 \times 6\) Hessian (마지막 pose의 information matrix, 다른 변수의 정보가 marginalize되어 합쳐진 것).

Schur complement: \(\Omega_{\text{last}}' = \Omega_{\text{last,last}} - \Omega_{\text{last,rest}}\Omega_{\text{rest,rest}}^{-1}\Omega_{\text{rest,last}}\). 큰 sparse system을 작은 dense system으로.

## 13. Wrap-up

12주가 끝났다. 이제 다음이 가능하다:

1. **manipulator FK / IK**: PoE 손으로 적기, Jacobian 손으로 구하기, IK iteration 한 step 직접.
2. **rigid body motion**: SE(3) composition, body/space twist, screw motion 직관.
3. **adjoint, covariance frame change**: SLAM 코드를 “왜 이 행렬이 transpose인지”까지 이해.
4. **Lie group optimization**: pose graph, factor graph의 backend가 무엇을 푸는지 정확히.
5. **수학과의 다리**: smooth manifold, Lie group, Lie algebra, Riemannian metric이라는 단어가 로봇 코드의 어디에 “직접 들어 있는지” 머릿속 매핑 완성.

### 12주 후 권장 follow-up

- **State estimation 심화**: Barfoot Ch.4 (Gaussian probability), Ch.8, 9 정독 + 직접 구현 (small VIO).
- **Riemannian geometry**: Lee Smooth Manifolds Ch.13 본격 + Petersen “Riemannian Geometry”.
- **Geometric control on Lie groups**: Bullo-Lewis, Bloch.
- **Diffusion / flow matching on Lie groups**: 최근 ML 논문군 (SE(3) diffusion, Riemannian flow matching).
- **Differentiable physics**: Brax, MuJoCo MPC, differentiable simulation.
- **Equivariant networks**: SE(3) / SO(3) equivariant point cloud / mesh networks (Cohen, Weiler 등).
- **VLA action representation**: pose head 설계, learned residual + factor graph.

각 follow-up이 이 스터디의 “언어” 위에서 자연스럽게 펼쳐진다. 그게 12주의 의미.

> **\(SE(3)\)는 그냥 \(4\times 4\) 행렬이 아니다. 같은 한 개의 6차원 manifold이지만, 우리가 매일 보는 거의 모든 로봇 계산이 그 위의 작은 문법들로 적힌다.**

스터디를 종료한다.
