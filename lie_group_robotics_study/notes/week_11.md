# Week 11: Wrench, Dynamics, Task-Space Control

## 1. 학습 목표

- Wrench \(\mathcal{F} = (m, f) \in \mathbb{R}^6\)의 정의와 frame 표현 (body / space wrench)을 안다.
- Virtual work principle로 \(\tau = J^T \mathcal{F}\)을 유도할 수 있다.
- Manipulator equation of motion \(M(\theta)\ddot\theta + C(\theta, \dot\theta)\dot\theta + g(\theta) = \tau\)의 각 항이 무엇인지 안다.
- Mass matrix \(M(\theta)\)가 “configuration space의 Riemannian metric”으로 해석된다는 의미를 안다 (sidebar 수준).
- 단순 task-space control (impedance, operational space)의 식을 따라갈 수 있다.

## 2. Why this matters

지금까지 우리는 “kinematics” — 어디에 있는지, 어떻게 움직이는지 — 만 다뤘다. 이제 **force와 dynamics**가 들어온다.

- end-effector에 force / wrench가 작용할 때, 어떤 joint torque를 발생시켜야 하나?
- 거꾸로, 주어진 joint torque로 어떤 end-effector force가 만들어지는가?
- 동역학식 \(M(\theta)\ddot\theta + C(\theta,\dot\theta)\dot\theta + g(\theta) = \tau\)에서 각 항은?
- 매뉴얼 조작 (impedance control), 컴플라이언트 제어 (compliance control), force/torque sensing 활용 — 모두 이 위에서.

수학적으로 가장 중요한 결과: **\(\tau = J^T \mathcal{F}\)**. transpose. 이건 “virtual work”라는 한 줄 원리에서 나온다.

그리고 mass matrix \(M(\theta)\)를 잘 보면 — “configuration마다 다른 \(\theta\) 위에 놓인 quadratic form”. 이게 정확히 **Riemannian metric**의 정의. 우리는 이 사실을 깊이는 안 가지만, **mass matrix를 “configuration space의 자연스러운 metric”으로 보는 관점**이 imitation learning / DMP / operational space의 여러 알고리즘 뒤에 깔린다는 것을 알아둔다.

## 3. 읽을 범위

- **Modern Robotics**: Ch.3.4 (Wrenches), Ch.5.2 (Statics), **Ch.8 (Dynamics)**, Ch.11 (Control 일부).
- **Barfoot**: 안 펴도 된다 (이 주차는 dynamics, Barfoot은 추정).
- **Lee**: Ch.13 “Riemannian Metrics” sidebar용. 필요할 때만.

## 4. 핵심 정의

### 정의 1. Wrench

- **직관**: 강체에 작용하는 force와 moment를 하나의 6-vector로.
- **정의**: \(\mathcal{F} = \begin{bmatrix} m \\ f \end{bmatrix} \in \mathbb{R}^6\), \(m\) = moment (Nm), \(f\) = force (N).
- **로봇에서의 의미**: end-effector에 가해지는 외력, contact force, contact moment.

(컨벤션: twist를 \((\omega, v)\)로 적었으므로 그 dual인 wrench도 \((m, f)\) 순서. force가 아래.)

### 정의 2. Body / Space wrench

- **Body wrench** \(\mathcal{F}_b\): end-effector frame에서 본 force/moment.
- **Space wrench** \(\mathcal{F}_s\): world frame에서 본 같은 wrench.
- **변환**: \(\mathcal{F}_s = (\mathrm{Ad}_{T^{-1}})^T \mathcal{F}_b\), 또는 \(\mathcal{F}_b = (\mathrm{Ad}_T)^T \mathcal{F}_s\).

(twist는 \(\mathrm{Ad}\), wrench는 그 transpose. duality.)

### 정의 3. Virtual work

- **직관**: small displacement \(\delta\theta\)에 대해 force가 한 일.
- **정의**: \(\delta W = \tau^T \delta\theta = \mathcal{F}^T \mathcal{V}\delta t\) (continuous time) or \(\mathcal{F}^T \delta\xi\) (discrete tangent).

### 정의 4. Manipulator equation of motion

- **정의**:
\[
M(\theta)\ddot\theta + C(\theta, \dot\theta)\dot\theta + g(\theta) = \tau.
\]
- **각 항**:
  - \(M(\theta) \in \mathbb{R}^{n\times n}\): mass matrix (\(\theta\) 의존). symmetric positive definite.
  - \(C(\theta, \dot\theta)\dot\theta\): Coriolis + centrifugal.
  - \(g(\theta)\): gravity.
  - \(\tau\): joint torque (입력).

### 정의 5. Operational-space dynamics (Khatib)

end-effector twist를 state로 한 동역학.

\[
\Lambda(x)\ddot x + \mu(x, \dot x) + p(x) = \mathcal{F},
\]

where \(\Lambda = (JM^{-1}J^T)^{-1}\) (task-space mass matrix), 등.

### 정의 6. Mass matrix as Riemannian metric (sidebar)

- **직관**: \(M(\theta)\)은 configuration space \(\mathcal{C}\)의 각 점에서 tangent vector (joint velocity \(\dot\theta\))에 “길이”를 부여하는 inner product.
- **수학적 정의**: kinetic energy \(K = \tfrac{1}{2}\dot\theta^T M(\theta) \dot\theta\)이 “\(\mathcal{C}\) 위의 Riemannian metric \(g\)으로 정의된 norm-squared”. 즉 \(g_\theta(\dot\theta, \dot\theta) = \dot\theta^T M(\theta) \dot\theta\).
- **결과**: 자유로운 (force 없는) 운동의 trajectory = geodesic of this metric. constrained mechanics가 Riemannian 기하의 본격적 도구.

## 5. 핵심 공식

### 공식 1. Statics (\(\tau = J^T \mathcal{F}\))

equilibrium에서 (가속 0, 외부 wrench만 vs joint torque의 균형):

\[
\tau = J^T \mathcal{F}.
\]

Body form: \(\tau = J_b^T \mathcal{F}_b\). Space form: \(\tau = J_s^T \mathcal{F}_s\).

증명 (virtual work): joint가 \(\delta\theta\)만큼 움직이면 end-effector는 \(J\delta\theta = \mathcal{V}\delta t\). work balance: \(\tau^T\delta\theta = \mathcal{F}^T J \delta\theta\) for all \(\delta\theta\) → \(\tau = J^T \mathcal{F}\).

### 공식 2. Wrench frame change

\[
\mathcal{F}_b = (\mathrm{Ad}_T)^T \mathcal{F}_s.
\]

Twist의 \(\mathcal{V}_s = \mathrm{Ad}_T \mathcal{V}_b\)와 “transpose 관계”.

### 공식 3. Mass matrix from PoE

\[
M(\theta) = \sum_i \mathcal{G}_i^{\text{(PoE form, link inertia)}},
\]

closed form은 MR Ch.8.3 (재귀적 Newton-Euler 또는 Lagrangian 방식). 본 노트는 “mass matrix가 \(\theta\)에 따라 변하고 symmetric positive definite”라는 사실까지만 잡는다.

### 공식 4. Lagrangian dynamics

\(L = K - U\) (kinetic - potential):

\[
\frac{d}{dt}\frac{\partial L}{\partial \dot\theta} - \frac{\partial L}{\partial \theta} = \tau.
\]

전개하면 \(M\ddot\theta + C\dot\theta + g = \tau\) (Coriolis \(C\)의 element-by-element 정의는 Christoffel symbol과 정확히 일치 — sidebar).

### 공식 5. Christoffel-style Coriolis

\[
C_{ij}(\theta, \dot\theta) = \sum_k \Gamma_{ijk}\dot\theta_k, \quad \Gamma_{ijk} = \tfrac{1}{2}\left(\frac{\partial M_{ij}}{\partial \theta_k} + \frac{\partial M_{ik}}{\partial \theta_j} - \frac{\partial M_{jk}}{\partial \theta_i}\right).
\]

이게 정확히 Riemannian geometry의 Christoffel symbol. **mass matrix가 metric일 때 geodesic equation에 나타나는 그 항**. 우리는 이 사실까지만 본다.

### 공식 6. Impedance control law (간단형)

end-effector를 “virtual mass + spring + damper”로 동작하게:

\[
\Lambda_d(x)\ddot e + K_d\dot e + K_p e = \mathcal{F}_{\text{ext}},
\]

where \(e = x_d - x\) (pose error). joint torque로 구현:

\[
\tau = J^T(\Lambda(JM^{-1}J^T)\ddot x_d + \cdots).
\]

(자세한 form은 Khatib 또는 MR Ch.11.6.)

### 공식 7. Operational-space mass

\[
\Lambda(x) = (J M^{-1} J^T)^{-1}.
\]

joint space mass matrix를 task space로 “pullback”하는 변환.

## 6. 손계산 예제

### 예제 1. 2R arm statics

2R planar arm, end-effector에 \(\mathcal{F}_b = (0, 0, 0, F, 0, 0)\) (body x 방향 force \(F\)). \(\theta = (\pi/4, \pi/4)\) 자세에서 joint torque 계산.

Week 9 body Jacobian 일반 form: \(J_b(\theta_1, \theta_2)\)의 \(v_x\) row \((L_1\sin\theta_2, 0)\), \(v_y\) row \((L_1\cos\theta_2 + L_2, L_2)\) (단, 이 form은 \(\theta_2\)에만 의존, 회전 부분 invariant). \(\theta_2 = \pi/4\): \(\sin = \cos = 1/\sqrt 2\).

\(J_b(\pi/4, \pi/4) = \begin{bmatrix} 0 & 0 \\ 0 & 0 \\ 1 & 1 \\ L_1/\sqrt 2 & 0 \\ L_1/\sqrt 2 + L_2 & L_2 \\ 0 & 0 \end{bmatrix}\).

\(\tau = J_b^T \mathcal{F}_b = J_b^T (0, 0, 0, F, 0, 0)\). 각 component:

\(\tau_1 = (0, 0, 1, L_1/\sqrt 2, L_1/\sqrt 2 + L_2, 0) \cdot (0,0,0,F,0,0) = L_1 F/\sqrt 2\).
\(\tau_2 = (0, 0, 1, 0, L_2, 0) \cdot (0,0,0,F,0,0) = 0\).

\(L_1 = L_2 = 1\) 가정: \(\tau_1 = F/\sqrt 2 \approx 0.707 F\), \(\tau_2 = 0\). 해석: body x 방향 push는 joint 2에 직접 영향 없음 (그 axis가 z이므로 z 방향 force 만들 수 있어도 body x 방향은 다른 component) 이지만 joint 1은 회전모멘트 발생.

### 예제 2. Wrench frame change

위의 \(\mathcal{F}_b\)를 space wrench로 변환. \(T(\pi/4, \pi/4)\)의 자세: end-effector 위치 = (\(\cos(\pi/4) + \cos(\pi/2), \sin(\pi/4) + \sin(\pi/2)) = (1/\sqrt 2, 1/\sqrt 2 + 1)\), orientation = \(R_z(\pi/2)\). \(T = (R_z(\pi/2), (1/\sqrt 2, 1/\sqrt 2 + 1, 0))\).

\(\mathcal{F}_s = (\mathrm{Ad}_{T^{-1}})^T \mathcal{F}_b\). 또는 더 직접: \(\mathrm{Ad}_T^T\)을 정확히 계산.

\(\mathrm{Ad}_T = \begin{bmatrix} R & 0 \\ [p]R & R \end{bmatrix}\), \(\mathrm{Ad}_T^T = \begin{bmatrix} R^T & R^T[p]^T \\ 0 & R^T \end{bmatrix} = \begin{bmatrix} R^T & -R^T[p] \\ 0 & R^T \end{bmatrix}\) (since \([p]^T = -[p]\)).

\(\mathcal{F}_s = (\mathrm{Ad}_T)^T \mathcal{F}_b\) 가 아니라 \(\mathcal{F}_s = (\mathrm{Ad}_{T^{-1}})^T \mathcal{F}_b = ((\mathrm{Ad}_T)^{-T})\mathcal{F}_b\). 즉 inverse transpose. 직접 계산은 복잡하니 형식만 기억.

해석적으로: body x 방향 force는 world frame에서 “현재 end-effector orientation에 따른 x”. \(R_z(\pi/2)\)는 body x를 world y로 옮김. 따라서 \(\mathcal{F}_s\)의 force 부분 = \((0, F, 0)\) (force 그대로의 단순 회전). moment 부분에는 “end-effector가 origin에서 \((1/\sqrt 2, 1/\sqrt 2 + 1, 0)\) 떨어졌으므로 추가 moment” = \(p \times f\) of world = (\(1/\sqrt 2, 1/\sqrt 2 + 1, 0\)) × \((0, F, 0)\) = \((0, 0, F/\sqrt 2)\). 즉 \(\mathcal{F}_s = ((0, 0, F/\sqrt 2), (0, F, 0))\).

(\(\tau = J_s^T\mathcal{F}_s\) 으로 검증하면 \(\tau\) 같은 값 나옴.)

### 예제 3. Mass matrix of 1-link arm

단일 link, 길이 \(L\), 질량 \(m\), 끝에 point mass. \(\theta\) = z회전.

위치: \((L\cos\theta, L\sin\theta, 0)\), 속도: \((-L\sin\theta\dot\theta, L\cos\theta\dot\theta, 0)\), 속도 제곱: \(L^2\dot\theta^2\). \(K = \tfrac{1}{2}mL^2\dot\theta^2\). 따라서 \(M(\theta) = mL^2\) (스칼라, \(\theta\) 독립). 1-link는 mass matrix가 상수.

### 예제 4. Mass matrix of 2R arm (point masses)

2-link arm, 두 끝에 point mass \(m_1, m_2\). \(K\) 계산은 standard. 결과 (Spong-style):

\(M(\theta) = \begin{bmatrix} m_1 L_1^2 + m_2(L_1^2 + L_2^2 + 2L_1L_2\cos\theta_2) & m_2(L_2^2 + L_1L_2\cos\theta_2) \\ m_2(L_2^2 + L_1L_2\cos\theta_2) & m_2 L_2^2 \end{bmatrix}\).

핵심 관찰: \(\theta_2\)에 의존. **mass matrix가 configuration에 따라 변한다**. 따라서 “configuration space의 metric”이라는 표현이 자연스러움.

### 예제 5. Mass matrix as Riemannian metric (sidebar)

위 \(M(\theta)\)을 “\(T^2\) 위의 metric”으로 보면, \(\theta_2 = 0\)에서 두 joint 방향이 가장 “coupled” (off-diagonal 큼), \(\theta_2 = \pi/2\)에서 “직교” (off-diagonal = 0). geodesic은 “일정 KE로 흐르는 무력 운동”의 trajectory — coupling에 따라 직선이 아닌 곡선.

이게 “mass matrix가 metric”이라는 말의 정량적 의미.

## 7. 구조적 해석

### (a) Wrench는 twist의 dual

vector space \(\mathfrak{se}(3) \cong \mathbb{R}^6\)의 dual space는 자기 자신 (finite-dim에서). 그러나 frame change rule이 “transpose, inverse”로 다르다. 그래서 **twist와 wrench는 같은 6-vector이지만 다른 종류의 객체** — \(\mathcal{V}^T \mathcal{F}\) 자체는 frame independent (real number = work).

### (b) \(\tau = J^T \mathcal{F}\)의 transpose는 우연이 아니다

“선형 사상 \(J: \mathbb{R}^n \to \mathbb{R}^6\)의 dual map은 \(J^T: \mathbb{R}^6 \to \mathbb{R}^n\)”의 정확한 표현. 우리가 joint velocity → twist에서 \(J\)를 썼다면, dual 양 (wrench → joint torque)에서는 자동으로 \(J^T\).

이게 “virtual work principle”의 한 줄 요약.

### (c) Mass matrix는 metric

vector space와 달리 “정해진 inner product”가 없는 manifold에서, mass matrix는 자연스러운 inner product. 이 metric이 (i) configuration에 따라 변함, (ii) symmetric positive definite — Riemannian metric의 정의 그대로.

이 관점이 **DMP, OS dynamics, learning under physical constraints**의 알고리즘들 (특히 “time-invariant equilibrium”과 “impedance modulation”) 뒤에서 작동.

### (d) Coriolis = Christoffel symbol

이 한 줄은 “mechanical system의 equation of motion은 Riemannian geodesic equation의 일반화”라는 거대한 사실의 핵심. \(\tau = 0, g = 0\)이면 trajectory는 geodesic. force / gravity는 “외력 항”.

geometric control on Lie groups (Bullo-Lewis)의 본격 출발점이지만, 우리 스터디는 여기서 멈춘다.

### (e) Operational-space pullback

\(\Lambda = (JM^{-1}J^T)^{-1}\)은 “task-space에서 본 effective mass”. joint mass matrix를 task-space로 옮기는 metric pullback. mechanical advantage의 정량적 표현.

## 8. 로보틱스 응용

### Force / Torque sensing

end-effector에 F/T sensor → wrench 측정 → joint torque로 변환 (\(\tau = J^T\mathcal{F}\)). force-controlled assembly (peg-in-hole 등).

### Impedance / compliance control

“end-effector를 spring처럼 동작하게” → \(\mathcal{F} = K_p e + K_d \dot e\) virtual force → \(\tau = J^T\mathcal{F}\). 표면과 접촉할 때 안전.

### Operational space control (Khatib)

joint dynamics를 task space로 mapping해서 task-space에서 PD/impedance 직접. \(F_d = \Lambda \ddot x_d + \mu + p\). 어떤 task가 표면 추종일 때 유용.

### Gravity compensation

\(\tau = g(\theta)\) (zero velocity / acceleration). 손으로 arm을 끌면서 teaching에 핵심.

### Inverse dynamics control

“이 trajectory \(\theta_d(t)\)을 따라가려면 어떤 \(\tau\)?”. \(\tau = M(\theta)\ddot\theta_d + C\dot\theta_d + g\). nominal feedforward.

### Imitation learning under contact

contact-rich task (assembly, wiping)에서 force trajectory도 학습. 정확한 dynamics 모델이 효과적.

## 9. 수학적 위치: 로봇 개념과 수학 개념의 매핑

| 로봇에서 본 개념 | 수학에서의 이름 | 왜 중요한가 |
|---|---|---|
| wrench \(\mathcal{F}\) | element of \(\mathfrak{se}(3)^*\) (dual of Lie algebra) | twist의 dual |
| \(\tau = J^T \mathcal{F}\) | dual of Jacobian | virtual work = pairing |
| mass matrix \(M(\theta)\) | Riemannian metric on \(\mathcal{C}\) | 자연스러운 inner product |
| Coriolis term \(C\) | Christoffel symbols | metric으로부터 결정 |
| free motion trajectory | geodesic | metric의 “직선” |
| operational-space mass \(\Lambda\) | metric pullback by \(J\) | task-space의 effective metric |

## 10. 미분기하 / 리만기하 연결

### Riemannian metric

manifold \(M\) 위의 metric은 “각 점에서 tangent space에 inner product를 주는, 매끄럽게 변하는 family”. 우리의 \(M(\theta)\)이 정확히 이 정의.

### Geodesic equation

\(\ddot \theta^i + \Gamma^i_{jk}\dot\theta^j\dot\theta^k = 0\). 이걸 \(M(\theta)\)와 \(C\)로 다시 쓰면 \(M\ddot\theta + C\dot\theta = 0\) (\(g = 0\)). free mechanical motion = geodesic flow.

### Force as covector / cotangent vector

force = cotangent vector. 일반 미분기하에서 “gradient of potential”이 cotangent. \(\mathcal{F}\)도 cotangent (dual of \(\mathcal{V}\)). frame change rule이 다른 이유.

### Symplectic structure (sidebar of sidebar)

Hamiltonian mechanics: phase space \(T^*M\)의 symplectic structure. 이 노트는 안 다룬다.

### Lie group의 invariant metric

\(SE(3)\)는 bi-invariant metric을 안 가지지만, **rigid body** (single rigid body의 동역학)의 “kinetic energy metric”은 left-invariant. mass matrix는 일반 manipulator (multi-body)의 경우 invariant 안 됨 (configuration 의존).

## 11. 로봇러닝 연구 연결

- **Compliance / variable impedance learning**: PD gain matrix를 학습. policy가 stiffness, damping을 output → impedance control.
- **DMP with metric awareness**: dynamic movement primitive를 mass-aware하게 정의. coupling을 자연스럽게.
- **Learning inverse dynamics**: \(M(\theta), C, g\)을 neural net으로 학습. analytical model의 오차를 보정.
- **Contact-rich imitation**: 학습 데이터에 force trajectory 포함, \(J^T\) 통한 joint torque로 매핑.
- **Differentiable simulation**: gradient를 통한 policy / dynamics 학습. Brax, MuJoCo MPC 등.
- **Lagrangian / Hamiltonian neural networks**: physics-informed structure를 NN에 강제. \(L = K - U\) 형태를 가정한 학습 (Greydanus 2019).
- **Riemannian motion policies (Ratliff et al.)**: 여러 task의 “metric을 합성”해서 motion. 정확히 “여러 Riemannian metric의 weighted sum”.

## 12. 연습문제와 상세 풀이

### 문제 1. Virtual work로 \(\tau = J^T \mathcal{F}\) 유도

end-effector에 wrench \(\mathcal{F}\)가 가해질 때 joint torque가 \(\tau = J^T \mathcal{F}\)임을 virtual work로 유도하라.

**풀이.**
가상 displacement \(\delta\theta\)에 의한 end-effector twist: \(\mathcal{V}\delta t = J\delta\theta\). work by wrench: \(\delta W = \mathcal{F}^T\mathcal{V}\delta t = \mathcal{F}^T J\delta\theta\). 같은 work as joint side: \(\delta W = \tau^T\delta\theta\). 모든 \(\delta\theta\)에 대해 성립 → \(\tau^T = \mathcal{F}^T J\), \(\tau = J^T\mathcal{F}\). ✓

### 문제 2. Mass matrix의 positive definiteness

\(M(\theta)\)가 positive definite임을 “kinetic energy는 양수”에서 유도.

**풀이.**
\(K = \tfrac{1}{2}\dot\theta^T M(\theta)\dot\theta\). \(K \geq 0\), \(K = 0\) iff all velocities 0 → quadratic form positive (semi)definite. 일반적으로 strict positive (degenerate 케이스 제외) → positive definite.

### 문제 3. Mass matrix와 Cholesky

PD matrix \(M\)은 Cholesky factorization \(M = LL^T\). 이걸 “tangent space의 좋은 basis 변환”으로 해석.

**풀이.**
\(L^{-1}\)로 좌표 변환하면 \(M' = L^{-1}M L^{-T} = I\). 즉 “원래 \(\dot\theta\) 대신 \(\xi = L^T\dot\theta\)을 쓰면 metric이 identity”. configuration마다 다른 \(L\)을 쓰면 “locally Euclidean 좌표” 얻음 — Riemannian normal coordinates의 출발점.

### 문제 4. Operational-space mass 차원 검증

\(\Lambda = (JM^{-1}J^T)^{-1}\)의 크기. \(J: n \to 6\) (joint to twist). \(M\): \(n \times n\). 따라서 \(JM^{-1}J^T\)는 \(6 \times 6\), 그 inverse도 \(6 \times 6\). 즉 task space의 “mass matrix”는 6×6 (twist에 대한 quadratic form), 이게 task-space dynamics에서 \(\Lambda \ddot x = F\)의 그 \(\Lambda\).

### 문제 5. Wrench의 work invariance

\(\mathcal{F}_s^T \mathcal{V}_s = \mathcal{F}_b^T \mathcal{V}_b\)임을 보여라.

**풀이.**
\(\mathcal{V}_s = \mathrm{Ad}_T \mathcal{V}_b\), \(\mathcal{F}_s = (\mathrm{Ad}_T)^{-T}\mathcal{F}_b\) (wrench frame change). 

\(\mathcal{F}_s^T \mathcal{V}_s = \mathcal{F}_b^T(\mathrm{Ad}_T)^{-1}\mathrm{Ad}_T\mathcal{V}_b = \mathcal{F}_b^T\mathcal{V}_b\). ✓

해석: instantaneous power (work per time)는 frame independent — physical quantity.

## 13. 다음 주와의 연결

이번 주: wrench, dynamics, mass matrix as metric. 다음 주 (마지막, Week 12)는 **state estimation, pose graph on Lie groups**.

- two-pose graph residual \(\log(Z_{ij}^{-1}T_i^{-1}T_j)^\vee\).
- 그 residual의 Jacobian (\(T_i, T_j\)에 대한). adjoint가 등장.
- Gauss-Newton on multiple pose variables → SE(3) 위 large-scale optimization.
- covariance frame change with adjoint.
- robot learning에서의 “learned residual” 그림 (e.g. learned dynamics + factor graph).

미리 풀어둘 것: 두 pose \(T_1, T_2\)와 measurement \(Z_{12}\)가 있다. residual \(r = \log(Z_{12}^{-1}T_1^{-1}T_2)^\vee\)을 \(T_1\)이 작게 perturb될 때 어떻게 변하는지 1차로 계산해 보기. 이 “Jacobian of residual w.r.t. pose”가 SLAM의 핵심 행렬.
