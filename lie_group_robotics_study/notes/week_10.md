# Week 10: Inverse Kinematics와 Optimization on SE(3)

## 1. 학습 목표

- IK를 “SE(3) 위의 manifold optimization 문제”로 정식화할 수 있다.
- Newton’s method / Gauss-Newton의 manifold version을 안다. linearize → step → retract.
- damped least-squares (DLS)의 motivation을 안다 — singularity 근처에서 condition 문제.
- 단순 manipulator에서 IK 한 step을 손계산할 수 있다.
- Multi-objective IK (pose + joint limit + manipulability)의 일반적 형식을 안다.

## 2. Why this matters

Inverse kinematics는 manipulator 사용의 가장 자주 나오는 계산.

“이 end-effector pose \(T_d\)에 도달하려면 joint angle \(\theta\)는 무엇이어야 하나?” → analytic으로 풀리는 경우 (UR robot 6R 등 특수 구조) 있지만, 일반적으로는 **반복 알고리즘**으로 푼다.

그 반복의 본질은:
- 현재 \(\theta_k\)에서 error를 측정.
- Jacobian으로 “이 방향으로 가면 error가 줄어드는” \(\Delta\theta\) 계산.
- \(\theta_{k+1} = \theta_k + \Delta\theta\) 업데이트.

이게 사실은 **SE(3) 위의 Newton’s method**의 특수 case. 같은 패턴이 SLAM의 pose graph optimization (Week 12), MPC의 trajectory optimization, calibration, registration에 그대로 적용된다.

이 주차는 “IK라는 구체적 사례를 통해, manifold 위 optimization을 직관적으로 안다”에 집중한다.

## 3. 읽을 범위

- **Modern Robotics**: **Ch.6 전체**. 특히 §6.2 (Newton-Raphson IK), §6.2.2 (numerical IK algorithm).
- **Barfoot**: §8.1 (pose estimation as optimization). 참고로.
- **Lee**: 안 펴도 된다.

## 4. 핵심 정의

### 정의 1. IK problem

- **직관**: 주어진 \(T_d \in SE(3)\)에 대해 \(T(\theta) = T_d\)인 \(\theta\)를 찾기.
- **정의 (least-squares form)**:
\[
\theta^* = \arg\min_\theta \tfrac{1}{2}\|\log(T(\theta)^{-1}T_d)^\vee\|^2.
\]
- **로봇에서의 의미**: pose error의 tangent vector를 minimize.

### 정의 2. Manifold optimization step

\(M\) manifold (여기서는 \(\theta \in \mathbb{R}^n\) 단순; goal: residual을 \(\mathbb{R}^6\)에서 minimize).

step의 일반 패턴:
1. **Linearize**: 현재 \(\theta_k\)에서 residual \(r(\theta) = \log(T(\theta)^{-1}T_d)^\vee\) 근사 → \(r(\theta_k + \Delta\theta) \approx r(\theta_k) - J_b\Delta\theta\) (자세히는 부호 + Jacobian 형태 — MR Ch.6).
2. **Step**: \(\Delta\theta = J_b^{-1}r(\theta_k)\) (또는 pseudoinverse / DLS).
3. **Retract**: \(\theta_{k+1} = \theta_k + \Delta\theta\). joint space에서는 단순 더하기 (configuration space가 \(T^n\)이지만 local에서는 \(\mathbb{R}^n\)와 동치). pose space에서는 exp이 retraction.

### 정의 3. Damped Least-Squares (DLS, aka Levenberg)

\[
\Delta\theta = J^T(JJ^T + \lambda^2 I)^{-1}\xi,
\]
where \(\lambda > 0\)이 damping. \(\lambda \to 0\): pseudoinverse. \(\lambda \to \infty\): gradient descent. 중간값이 “안정과 속도의 trade-off”.

### 정의 4. Retraction on SE(3)

- **직관**: tangent vector \(\xi \in \mathfrak{se}(3)\)를 group 원소로 “끌어올리는” 사상.
- **예**: \(R_T(\xi) = T\exp(\xi^\wedge)\) (right retraction). exp이 가장 자연스러움.
- **로봇에서의 의미**: optimization step의 결과 (tangent space의 update)를 group에 다시 매핑.

### 정의 5. Cost function on SE(3)

\(c(T) = f(\log(T^{-1}T_d)^\vee)\) 형태. 일반적으로 quadratic in \(\xi\). \(c(T_d) = 0\), 그 외에서 양수.

## 5. 핵심 공식

### 공식 1. Newton-Raphson IK (Body form)

\(\xi_b(\theta) = \log(T(\theta)^{-1}T_d)^\vee \in \mathbb{R}^6\).

\[
\theta_{k+1} = \theta_k + J_b(\theta_k)^{-1}\xi_b(\theta_k).
\]

\(J_b\)가 정사각 (\(n = 6\) and invertible)이면 직접 inverse. 그렇지 않으면 pseudoinverse.

### 공식 2. Pseudo-inverse step

\(n \neq 6\) 또는 singular 근처에서:

\[
\Delta\theta = J_b^\dagger \xi_b, \quad J_b^\dagger = J_b^T(J_bJ_b^T)^{-1} \text{ (n} \geq 6\text{ case)}.
\]

\(n > 6\)일 때 redundancy → null space optimization 가능.

### 공식 3. Damped Least-Squares

\[
\Delta\theta = J_b^T(J_bJ_b^T + \lambda^2 I)^{-1}\xi_b.
\]

또는 동치인 “Tikhonov regularized” 형태:

\[
\Delta\theta = \arg\min_x \|\xi_b - J_bx\|^2 + \lambda^2\|x\|^2.
\]

### 공식 4. Step size selection

step \(\alpha\)로 update:

\[
\theta_{k+1} = \theta_k + \alpha \Delta\theta.
\]

\(\alpha = 1\)이 기본. 발산 시 line search로 줄임.

### 공식 5. Convergence criterion

\(\|\xi_b\| < \epsilon\) 또는 \(\|\Delta\theta\| < \epsilon_\theta\). 보통 \(\epsilon \approx 10^{-3}\) (rad/m mixed).

### 공식 6. Multi-objective IK (general)

\[
\min_\theta \tfrac{1}{2}\|\xi_b(\theta)\|^2 + \lambda_1 \mathrm{Cost}_{\text{joint limit}}(\theta) + \lambda_2 \mathrm{Cost}_{\text{manipulability}}(\theta).
\]

이 형태의 Gauss-Newton step은 각 cost의 Jacobian을 합쳐서 \(J_{\text{aug}}\) 만들고 동일 방식.

## 6. 손계산 예제

### 예제 1. 2R planar IK 한 step

\(L_1 = L_2 = 1\), 목표 \(T_d\)의 end-effector position \((1, 1, 0)\), orientation \(R_z(\pi/2)\). 즉

\(T_d = \begin{bmatrix} R_z(\pi/2) & (1, 1, 0) \\ 0 & 1 \end{bmatrix}\).

초기 \(\theta_0 = (0, 0)\). \(T(\theta_0) = M = \begin{bmatrix} I & (2, 0, 0) \\ 0 & 1 \end{bmatrix}\).

error: \(T(\theta_0)^{-1}T_d\) 회전부분 = \(R_z(\pi/2)\), 병진부분 = \(R_z(\pi/2)\)의 inverse 후 \(\cdot (1, 1, 0) - (2, 0, 0)\)? — 정확히:

\(T(\theta_0)^{-1} = \begin{bmatrix} I & (-2, 0, 0) \\ 0 & 1 \end{bmatrix}\).

\(T(\theta_0)^{-1}T_d = \begin{bmatrix} R_z(\pi/2) & (-2 + 1, 0 + 1, 0) \\ 0 & 1 \end{bmatrix} = \begin{bmatrix} R_z(\pi/2) & (-1, 1, 0) \\ 0 & 1 \end{bmatrix}\).

log: 회전 부분 → \(\omega = (0, 0, \pi/2)\). translation 부분 → \(v = G(\pi/2)^{-1}(-1, 1, 0)\). \(G(\pi/2)\) (Week 6 예제 5) = \(\begin{bmatrix} 1 & -1 & 0 \\ 1 & 1 & 0 \\ 0 & 0 & \pi/2 \end{bmatrix}\). \(G(\pi/2)^{-1}\) = \(\frac{1}{2}\begin{bmatrix} 1 & 1 & 0 \\ -1 & 1 & 0 \\ 0 & 0 & 4/\pi \end{bmatrix}\). \(\cdot(-1, 1, 0) = \frac{1}{2}(0, 2, 0) = (0, 1, 0)\).

따라서 \(\xi_b = (0, 0, \pi/2, 0, 1, 0)\).

Body Jacobian at \(\theta_0 = (0, 0)\) (Week 9 예제 2 form): \(J_b(0, 0)\)에서 \(\theta_2 = 0\). \(J_{b,1} = ((0, 0, 1), (0, L_1 + L_2, 0)) = (0, 0, 1, 0, 2, 0)\). \(J_{b,2} = (0, 0, 1, 0, 1, 0)\).

\(J_b(0,0) = \begin{bmatrix} 0 & 0 \\ 0 & 0 \\ 1 & 1 \\ 0 & 0 \\ 2 & 1 \\ 0 & 0 \end{bmatrix}\).

\(J_b\)는 \(6 \times 2\), redundant 아닌데 over-determined. \(\xi_b = (0, 0, \pi/2, 0, 1, 0)\)을 정확히 표현 가능한가? 필요한 운동: \(\omega_z = \pi/2\), \(v_y = 1\), 다른 모두 0.

\(J_b\dot\theta = (0, 0, \dot\theta_1 + \dot\theta_2, 0, 2\dot\theta_1 + \dot\theta_2, 0)\).

\(\omega_z = \dot\theta_1 + \dot\theta_2 = \pi/2\), \(v_y = 2\dot\theta_1 + \dot\theta_2 = 1\). 두 방정식, 두 미지수.

빼기: \(\dot\theta_1 = 1 - \pi/2 \approx -0.571\). \(\dot\theta_2 = \pi/2 - \dot\theta_1 = \pi - 1 \approx 2.142\).

\(\Delta\theta = (-0.571, 2.142)\). 즉 \(\theta_1 \approx -0.571, \theta_2 \approx 2.142\) 한 step에 도달.

verify: 위 \(\theta\)에서 \(T(\theta)\) 직접 계산해 \(T_d\)와 비교. \(\theta_1 + \theta_2 = \pi/2\) ✓ (회전 일치). position: \((L_1\cos\theta_1 + L_2\cos(\theta_1+\theta_2), L_1\sin\theta_1 + L_2\sin(\theta_1+\theta_2)) = (\cos(-0.571) + \cos(\pi/2), \sin(-0.571) + \sin(\pi/2)) = (0.840 + 0, -0.541 + 1) = (0.840, 0.459)\). 목표 \((1, 1)\)와 다르다. 즉 한 step에 도달 안 함 — Jacobian linearization이 정확하지 않은 (\(\xi_b\)가 작지 않은) 영역에서는 한 step 부족.

해석: 이번 update가 “1차 근사로 옳은 방향”이지만, 큰 step이라 manifold 곡률 효과로 정확히 도달하지 못함. 2~3번 더 iteration하면 수렴.

### 예제 2. DLS 적용

위에서 \(J_b J_b^T\)을 계산. \(J_b\)의 \(6\times 2\) 형태에서 \(J_b^T J_b\) (작은쪽)이 더 자연:

\(J_b^T J_b = \begin{bmatrix} 1 + 4 & 1 + 2 \\ 1 + 2 & 1 + 1 \end{bmatrix} = \begin{bmatrix} 5 & 3 \\ 3 & 2 \end{bmatrix}\), \(\det = 1\), invertible.

\(\Delta\theta = (J_b^TJ_b + \lambda^2 I)^{-1}J_b^T \xi_b\). \(\lambda^2 = 0.1\): \((J_b^TJ_b + 0.1 I) = \begin{bmatrix} 5.1 & 3 \\ 3 & 2.1 \end{bmatrix}\), \(\det = 10.71 - 9 = 1.71\). inverse \(\approx \frac{1}{1.71}\begin{bmatrix} 2.1 & -3 \\ -3 & 5.1 \end{bmatrix}\).

\(J_b^T\xi_b\): \(J_b^T\)는 \(2\times 6\). \((J_{b,1})^T \xi_b = (0,0,1,0,2,0)\cdot(0,0,\pi/2,0,1,0) = \pi/2 + 2 \approx 3.571\). \((J_{b,2})^T\xi_b = \pi/2 + 1 \approx 2.571\).

\(\Delta\theta_{\text{DLS}} \approx \frac{1}{1.71}\begin{bmatrix} 2.1\cdot 3.571 - 3\cdot 2.571 \\ -3\cdot 3.571 + 5.1\cdot 2.571 \end{bmatrix} = \frac{1}{1.71}\begin{bmatrix} 7.50 - 7.71 \\ -10.71 + 13.11 \end{bmatrix} = \frac{1}{1.71}\begin{bmatrix} -0.21 \\ 2.40 \end{bmatrix} \approx \begin{bmatrix} -0.12 \\ 1.40 \end{bmatrix}\).

vs pseudo-inverse 결과 \((-0.571, 2.142)\). DLS는 step 크기가 작아짐 — \(\lambda\)가 “브레이크” 역할. singularity 근처 안전성을 위한 trade-off (수렴 속도 ↓, 안정성 ↑).

### 예제 3. Singular 근처 한 step

\(\theta_0 = (0, 0)\)에서 \(\theta_2 = 0\) — 이미 singular 근처 (예제 1 참고). 만약 목표가 “arm 펼친 방향 더 멀리”이면 (e.g., \(T_d\)의 position \((3, 0, 0)\) — 도달 불가) — pseudo-inverse update는 큰 \(\Delta\theta\)을 만들고 발산 가능. DLS는 안정.

### 예제 4. 2R IK convergence (개념적)

대부분의 좋은 starting point에서 Newton-Raphson은 2~5 iteration에 \(\|\xi_b\| < 10^{-6}\) 도달. 다만 (i) wrist singularity 근처, (ii) reach 한계 근처, (iii) joint limit 활성 — 같은 케이스에서는 발산 또는 oscillation.

### 예제 5. SE(3) Gauss-Newton의 일반 형식

residual \(r(\theta) = \log(T(\theta)^{-1}T_d)^\vee\), cost \(c(\theta) = \frac{1}{2}\|r\|^2\).

Gauss-Newton step:
\[
\Delta\theta = (J^T J)^{-1}J^T r,
\]
where \(J = \partial r / \partial \theta\). \(J\)와 body Jacobian 사이 관계: \(J = -J_b\) (Jacobian of \(\log(T^{-1}T_d)^\vee\) w.r.t. \(T\) is related to \(J_b\) plus log map의 미분 — 작은 \(\xi\)에서는 \(\approx -I\)). 자세한 form은 Barfoot §8.

## 7. 구조적 해석

### (a) IK = local linear approximation + retraction

“Newton’s method on a manifold”의 표준 패턴. residual을 tangent space에서 linearize → step → exp으로 retract. SE(3)에서는 retract가 자연스러움 (exp).

### (b) Jacobian이 두 곳에서 등장

(i) FK \(T(\theta)\)의 미분 (Week 9의 \(J_b\)).
(ii) residual \(\log(\cdot)\)의 미분 (log map의 differential).

두 번째는 “small \(\xi\)에서 \(\approx I\)”의 1차 근사를 쓰면 무시 가능. 정확히는 “Jacobian of log map” (Barfoot §7.1.4의 left/right Jacobian \(J_L, J_R\)).

### (c) Pseudoinverse vs DLS

pseudoinverse: 정확하지만 singular 근처에서 “\(\det(JJ^T) \to 0\)”이라 \(\Delta\theta \to \infty\). DLS: 약간의 bias로 safe step. 두 alternative.

또 다른 alternative: Levenberg-Marquardt — \(\lambda\)를 매 step adaptive하게.

### (d) Retraction의 선택

joint space에서는 단순 \(\theta + \Delta\theta\)이지만, **manifold 위 optimization 일반론**에서는 \(T \leftarrow T \exp(\Delta\xi^\wedge)\) 같은 형태. Week 12에서 pose graph optimization은 이 form을 쓴다.

### (e) Local convergence

Newton-Raphson은 local quadratic convergence (충분히 가까운 start에서). global convergence는 별도 — 종종 multi-start, graph search, sampling으로 보완.

## 8. 로보틱스 응용

### Manipulator IK in real-time

robotic arm의 task-space command를 매 control cycle (~1 ms) IK로 변환. damped least-squares가 표준.

### Calibration (hand-eye, robot-world)

“카메라가 본 객체 pose와 robot이 들고 있는 객체 pose를 일치시키는” transformation \(T\)을 추정. 정확히 SE(3) 위의 nonlinear least squares.

### Visual servoing

camera image에서 추출한 feature error를 “이 feature가 desired location으로 가는 end-effector twist”로 변환. \(J\)는 image Jacobian + body Jacobian의 합성.

### Trajectory optimization

start와 goal pose 사이의 trajectory를 optimize. cost = pose deviation + smoothness + obstacle. SE(3) 위의 Gauss-Newton / iLQR.

### Bundle adjustment / SLAM (preview Week 12)

다수의 camera pose와 landmark 위치를 모두 optimize. \(\sum_i \|r_i\|^2\)의 Gauss-Newton.

### Differentiable rendering pose estimation

object pose를 image gradient로 학습. forward = renderer, backward = SE(3) tangent gradient.

## 9. 수학적 위치: 로봇 개념과 수학 개념의 매핑

| 로봇에서 본 개념 | 수학에서의 이름 | 왜 중요한가 |
|---|---|---|
| IK iteration | Newton’s method on manifold | linearize → step → retract |
| pseudo-inverse | Moore-Penrose generalized inverse | 일반 선형대수 도구 |
| DLS | Tikhonov regularization | ill-conditioned 문제의 표준 |
| pose error \(\xi\) | log map = local chart at \(T_d\) | error를 vector로 |
| update via exp | retraction on Lie group | manifold 머무름 보장 |
| convergence | quadratic convergence of Newton | smooth function의 표준 결과 |

## 10. 미분기하 / 리만기하 연결

### Retraction의 일반론

manifold optimization에서 “tangent vector를 manifold 위의 점으로 옮기는” 매끄러운 사상이 retraction. Riemannian manifold에서는 “exponential map”이 자연스러운 선택. 우리는 Lie group이라 group exp을 쓴다.

### Newton’s method on manifolds (Absil-Mahony-Sepulchre)

cost function \(c: M \to \mathbb{R}\)의 critical point를 찾기 위한 Newton step:
1. Tangent space에서 quadratic approximation.
2. 그 quadratic의 minimum = Newton step in tangent.
3. retraction으로 manifold에 매핑.

우리의 IK는 \(M = T^n\) (또는 \(\mathbb{R}^n\) local), residual은 \(\mathbb{R}^6\)에 값. Gauss-Newton은 Hessian을 \(J^T J\)로 근사.

### Gauss-Newton의 미분기하

Gauss-Newton step = 1차 미분 정보만 사용하는 quasi-Newton. \(J^TJ\)가 Hessian의 “정정 부분”을 잡고, residual의 2차 미분은 무시. residual이 작을 때 정확도 좋음.

### Levenberg–Marquardt

trust region method의 한 형태. 매 step \(\lambda\)를 조정해 “quadratic model을 어디까지 믿을지” 결정.

### Manifold curvature와 step size

manifold 곡률이 크면 retract된 점이 “tangent 직선 예측”에서 멀어짐. SE(3)는 비교적 곡률 작아서 \(\alpha = 1\)이 보통 OK. SO(3) 멀리 떨어진 두 점 사이 IK는 큰 step에서 발산 가능.

## 11. 로봇러닝 연구 연결

- **Differentiable IK**: optimization 자체를 backprop이 흘러갈 수 있게. cvxpylayers, theseus, mintnet 같은 framework.
- **Learning IK initialization**: neural network가 좋은 \(\theta_0\)을 예측 → 그 후 Newton iteration. 멀티 모달 답 처리에 유리.
- **End-to-end manipulation policy with IK**: policy가 end-effector pose 출력 → 학습 inner-loop으로 IK → joint command. backward로 IK gradient.
- **Learning to optimize**: meta-learning으로 “이 task에서 좋은 step size, damping”을 학습.
- **Pose estimation in CV**: 6D object pose estimation 후 “refinement step”에서 Gauss-Newton (e.g. CosyPose, FoundationPose).
- **Trajectory diffusion + projection**: diffusion으로 noisy trajectory 생성 → IK / collision projection으로 feasible space에 끌어들임.

## 12. 연습문제와 상세 풀이

### 문제 1. 6-DOF arm IK 정사각 \(J\) case

\(J(\theta)\)가 \(6 \times 6\) invertible인 (대부분의 6-DOF arm) 경우, Newton step 식을 적어라.

**풀이.**
\(\Delta\theta = J_b(\theta_k)^{-1}\xi_b\), where \(\xi_b = \log(T(\theta_k)^{-1}T_d)^\vee\).

### 문제 2. Redundant arm (n > 6)의 null space

\(n = 7\) (e.g. Panda) arm. Jacobian \(6 \times 7\). pseudoinverse: \(J^\dagger = J^T(JJ^T)^{-1}\). null space: \(I - J^\dagger J\)의 image. null space projection으로 secondary task (e.g. joint center로 끌어당기기) 가능. 식 적기.

**풀이.**
\(\Delta\theta = J^\dagger \xi_b + (I - J^\dagger J)\Delta\theta_{\text{aux}}\). 첫 항: primary (pose) 달성. 두 번째 항: \(\xi_b\)에 영향 안 미치는 방향에서 secondary cost 줄임. 예: \(\Delta\theta_{\text{aux}} = -k(\theta_k - \theta_{\text{rest}})\)이면 “rest position으로 끌어당김”.

### 문제 3. DLS damping 선택

manipulability measure \(m = \sqrt{\det(JJ^T)}\). 자연스러운 adaptive \(\lambda\) = \(\lambda_0 (1 - m/m_{\max})\) — manipulability 높을수록 작은 damping, 낮을수록 큰 damping. 이런 식이 권장되는 이유?

**풀이.**
manipulability 높음 = 정확한 step 가능 → damping 작아도 OK. 낮음 = singularity 근처 → 큰 damping으로 발산 방지. adaptive로 “좋은 자세에서는 빠르게, 나쁜 자세에서는 안전하게”.

### 문제 4. Convergence quadratic 증명 sketch

Newton-Raphson의 local quadratic convergence를 \(\|\theta_{k+1} - \theta^*\| \leq c\|\theta_k - \theta^*\|^2\) 형태로 적고, manifold version에서 어떻게 일반화되는지 짧게.

**풀이.**
Euclidean Newton: smooth \(F\)의 Taylor \(F(\theta^* + \delta) = F(\theta^*) + J\delta + O(\delta^2)\). \(F(\theta^*) = 0\)이면 \(\delta_k = -J^{-1}F(\theta_k) + O(\delta_k^2)\), quadratic.

Manifold: residual을 tangent space에서 보고, retraction으로 다시 manifold에. retraction의 1차 정확도 (Absil)가 quadratic 보장. SE(3)에서 exp은 정확한 retraction (Lie group에서 1차 + 2차 모두 정확).

### 문제 5. Multi-objective IK

\(\min_\theta \|\xi_b\|^2 + \lambda \|c_{\text{joint}}\|^2\), where \(c_{\text{joint}}(\theta) = (\theta - \theta_{\text{rest}})\). Gauss-Newton step의 식을 적어라.

**풀이.**
augmented residual: \(r_{\text{aug}}(\theta) = \begin{bmatrix} \xi_b \\ \sqrt\lambda(\theta - \theta_{\text{rest}}) \end{bmatrix} \in \mathbb{R}^{6+n}\). Jacobian \(J_{\text{aug}} = \begin{bmatrix} -J_b \\ \sqrt\lambda I_n \end{bmatrix}\). Gauss-Newton:

\(\Delta\theta = -(J_{\text{aug}}^T J_{\text{aug}})^{-1}J_{\text{aug}}^T r_{\text{aug}} = -(J_b^T J_b + \lambda I)^{-1}(-J_b^T \xi_b + \lambda(\theta - \theta_{\text{rest}}))\).

\(\lambda = 0\)이면 순수 IK. \(\lambda\) 키우면 “rest로 끌어당기는 효과”.

## 13. 다음 주와의 연결

이번 주: SE(3) 위 optimization (IK) — linearize, step, retract. 다음 주(Week 11)는 **force / wrench / dynamics**.

- **Wrench \(\mathcal{F} = (m, f)\)**: end-effector에 가해지는 force + moment의 6-vector.
- **\(\tau = J^T \mathcal{F}\)**: virtual work, statics.
- **Equation of motion**: \(M(\theta)\ddot\theta + C(\theta, \dot\theta)\dot\theta + g(\theta) = \tau\). mass matrix.
- **Task-space dynamics**: \(M_x(x)\ddot x + \cdots = F_d\). impedance control.
- **(sidebar) Riemannian metric**: mass matrix를 configuration space의 metric으로 해석.

미리 풀어둘 것: \(\tau = J^T \mathcal{F}\)을 virtual work \(\delta W = \tau^T \delta\theta = \mathcal{F}^T \mathcal{V}\delta t = \mathcal{F}^T J \delta\theta dt\)에서 유도. 정확히 한 줄.
