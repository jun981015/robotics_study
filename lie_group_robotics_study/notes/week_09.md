# Week 9: Space/Body Jacobian과 Velocity Kinematics

## 1. 학습 목표

- Space Jacobian \(J_s(\theta)\)와 Body Jacobian \(J_b(\theta)\)의 정의와 각 column의 기하적 의미를 안다.
- PoE FK에서 Jacobian을 “column-by-column adjoint conjugation” 방식으로 직접 유도할 수 있다.
- \(J_s = \mathrm{Ad}_T J_b\)임을 안다.
- 단순 manipulator (2R, 3R)의 Jacobian을 손으로 계산할 수 있다.
- Jacobian의 rank가 떨어지는 점 = singular configuration의 의미를 안다.

## 2. Why this matters

지난 주: FK \(T(\theta)\)는 joint angle에서 end-effector pose로 가는 매끄러운 사상. 그 미분이 Jacobian.

왜 중요한가:

1. **Velocity 명령 매핑**: end-effector를 “이 twist로 움직이고 싶다” → 어떤 joint velocity \(\dot\theta\)를 줘야 하나? \(\mathcal{V} = J\dot\theta\)의 역.
2. **IK iteration**: 목표 pose에 도달하기 위해 “지금 어떻게 작은 joint update를 해야 하나?” 답은 \(\dot\theta = J^{-1}\mathcal{V}_{\text{error}}\) (또는 pseudoinverse).
3. **Force / wrench 매핑**: end-effector에 wrench \(\mathcal{F}\)가 작용할 때 필요한 joint torque \(\tau = J^T \mathcal{F}\). 정확히 transpose. Week 11.
4. **Singularity 감지**: \(J\)의 rank가 떨어지면 “어떤 방향의 end-effector 운동을 만들 수 없다”. dexterity의 척도.
5. **Optimization on SE(3)**: Gauss-Newton step의 미분이 Jacobian. Week 10.

이번 주는 Lie group 위에서 “미분이 깔끔하게 행렬로 떨어진다”는 사실의 본격 사용.

## 3. 읽을 범위

- **Modern Robotics**: **Ch.5 전체**. §5.1 (space/body Jacobian 정의), §5.2 (statics), §5.3 (singularity).
- **Barfoot**: §7.1.4 (SO(3) Jacobian), 참고로만.
- **Lee**: 안 펴도 된다.

## 4. 핵심 정의

### 정의 1. Space Jacobian \(J_s(\theta)\)

- **직관**: joint velocity → space twist의 선형 매핑.
- **정의**: \(\mathcal{V}_s = J_s(\theta)\dot\theta\), \(J_s \in \mathbb{R}^{6\times n}\).
- **column 형식**:
\[
J_s(\theta) = [\,J_{s,1}\ J_{s,2}\ \cdots\ J_{s,n}\,], \quad J_{s,i} = \mathrm{Ad}_{e^{[S_1]\theta_1}\cdots e^{[S_{i-1}]\theta_{i-1}}} S_i.
\]
즉 “joint \(i\)의 space screw를, joint 1..i-1의 운동에 의해 conjugate한 것”.
- **로봇에서의 의미**: 각 column이 “지금 구성에서 joint \(i\)를 단위 속도로 움직일 때 일어나는 space twist”.

### 정의 2. Body Jacobian \(J_b(\theta)\)

- **직관**: joint velocity → body twist.
- **정의**: \(\mathcal{V}_b = J_b(\theta)\dot\theta\), \(J_b \in \mathbb{R}^{6\times n}\).
- **column 형식**:
\[
J_{b,i} = \mathrm{Ad}_{e^{-[\mathcal{B}_n]\theta_n}\cdots e^{-[\mathcal{B}_{i+1}]\theta_{i+1}}}\mathcal{B}_i.
\]
즉 body screw \(\mathcal{B}_i\)를 “현재 구성에서 끝쪽 joint들의 누적 운동의 역”에 의해 conjugate.

### 정의 3. Space ↔ Body Jacobian

\[
J_s(\theta) = \mathrm{Ad}_{T(\theta)} J_b(\theta).
\]

Week 7 adjoint의 직접 응용. 같은 \(\dot\theta\)에 대해 \(\mathcal{V}_s = \mathrm{Ad}_T \mathcal{V}_b\)이 성립해야 하므로 자연.

### 정의 4. Singular configuration

- **직관**: 어떤 방향의 end-effector twist를 어떤 joint velocity로도 만들 수 없는 자세.
- **정의**: \(\mathrm{rank}(J(\theta)) < 6\) (또는 < min(6, n)).
- **로봇에서의 의미**: 이런 자세에서 IK가 ill-conditioned, force 전달이 무한대(또는 0)에 가까움. 회피 또는 신중 처리.

### 정의 5. Manipulability ellipsoid

- **직관**: 단위 \(\dot\theta\)이 만들 수 있는 end-effector twist의 범위를 그린 도형.
- **정의**: \(\{\mathcal{V} = J\dot\theta : \|\dot\theta\| \leq 1\}\). 6D ellipsoid (\(J\)가 full rank일 때).
- **로봇에서의 의미**: \(\det(JJ^T)\)을 monitor → singularity 가까움.

## 5. 핵심 공식

### 공식 1. PoE space form 미분 → space Jacobian column

\(T(\theta) = e^{[S_1]\theta_1}\cdots e^{[S_n]\theta_n}M\)을 \(\theta_i\)로 미분하면

\[
\frac{\partial T}{\partial \theta_i} = e^{[S_1]\theta_1}\cdots e^{[S_{i-1}]\theta_{i-1}}[S_i]e^{[S_i]\theta_i}\cdots e^{[S_n]\theta_n}M = [\,\text{conjugated }S_i\,] T.
\]

여기서 “conjugated \(S_i\)” = \(e^{[S_1]\theta_1}\cdots e^{[S_{i-1}]\theta_{i-1}} [S_i] e^{-[S_{i-1}]\theta_{i-1}}\cdots e^{-[S_1]\theta_1}\). 이게 \(J_{s,i}\)에 hat을 씌운 것.

따라서

\[
\dot T T^{-1} = \sum_i J_{s,i}^\wedge \dot\theta_i = \sum_i (\mathrm{Ad}_{e^{[S_1]\theta_1}\cdots e^{[S_{i-1}]\theta_{i-1}}} S_i)^\wedge \dot\theta_i.
\]

vee 취하면 \(\mathcal{V}_s = J_s(\theta)\dot\theta\).

### 공식 2. Body Jacobian column

대칭적 유도. body form FK \(T = M e^{[\mathcal{B}_1]\theta_1}\cdots\)을 미분.

\[
J_{b,i}(\theta) = \mathrm{Ad}_{e^{-[\mathcal{B}_n]\theta_n}\cdots e^{-[\mathcal{B}_{i+1}]\theta_{i+1}}} \mathcal{B}_i.
\]

마지막 joint (\(i = n\))의 column은 그냥 \(\mathcal{B}_n\) (자기 자신).

### 공식 3. Space ↔ Body Jacobian

\[
J_s(\theta) = \mathrm{Ad}_{T(\theta)} J_b(\theta).
\]

### 공식 4. End-effector velocity (multiple representations)

\[
\mathcal{V}_s = J_s\dot\theta, \quad \mathcal{V}_b = J_b\dot\theta, \quad \mathcal{V}_s = \mathrm{Ad}_T\mathcal{V}_b.
\]

### 공식 5. Singular configuration

\(\det(J(\theta)) = 0\) (\(n = 6\)) 또는 \(\det(JJ^T) = 0\) (\(n \neq 6\)).

\(\det(J_s) = \det(J_b)\) (because \(\det(\mathrm{Ad}_T) = 1\) for any \(T \in SE(3)\)).

### 공식 6. Statics (\(\tau = J^T \mathcal{F}\))

virtual work principle. \(\tau \in \mathbb{R}^n\) joint torque, \(\mathcal{F} \in \mathbb{R}^6\) end-effector wrench.

\[
\tau = J^T \mathcal{F}.
\]

Body form: \(\tau = J_b^T \mathcal{F}_b\). Space form: \(\tau = J_s^T \mathcal{F}_s\).

(자세한 wrench 정의는 Week 11.)

## 6. 손계산 예제

### 예제 1. 2R planar arm Space Jacobian

지난 주의 2R: \(S_1 = ((0,0,1), 0), S_2 = ((0,0,1), (0, -L_1, 0))\).

\(J_{s,1} = \mathrm{Ad}_I S_1 = S_1 = ((0,0,1), 0)\) (첫 column은 conjugation 없음).

\(J_{s,2} = \mathrm{Ad}_{e^{[S_1]\theta_1}}S_2\). \(e^{[S_1]\theta_1} = \begin{bmatrix} R_z(\theta_1) & 0 \\ 0 & 1 \end{bmatrix}\). adjoint = \(\begin{bmatrix} R_z(\theta_1) & 0 \\ 0 & R_z(\theta_1) \end{bmatrix}\).

\(\mathrm{Ad}_{e^{[S_1]\theta_1}}S_2\): 상위 3 = \(R_z(\theta_1)(0,0,1) = (0,0,1)\). 하위 3 = \(R_z(\theta_1)(0, -L_1, 0) = (L_1\sin\theta_1, -L_1\cos\theta_1, 0)\).

따라서 \(J_{s,2} = ((0,0,1), (L_1\sin\theta_1, -L_1\cos\theta_1, 0))\).

\(J_s(\theta) = \begin{bmatrix} 0 & 0 \\ 0 & 0 \\ 1 & 1 \\ 0 & L_1\sin\theta_1 \\ 0 & -L_1\cos\theta_1 \\ 0 & 0 \end{bmatrix}\) ((행은 \(\omega, v\), 열은 joint).

해석: 모든 joint가 z축 회전이라 \(\omega\) 부분은 \((0,0,1)\)로 일정. \(v\) 부분이 “회전축이 origin에서 얼마나 떨어졌는가”에 따라 변화 — joint 2의 회전중심이 link 1의 굽힘에 따라 움직임.

### 예제 2. 2R planar arm Body Jacobian

body screws (지난 주 예제 5): \(\mathcal{B}_1 = ((0,0,1), (0, L_1+L_2, 0))\), \(\mathcal{B}_2 = ((0,0,1), (0, L_2, 0))\).

\(J_{b,2} = \mathcal{B}_2 = ((0,0,1), (0, L_2, 0))\) (마지막 joint, conjugation 없음).

\(J_{b,1} = \mathrm{Ad}_{e^{-[\mathcal{B}_2]\theta_2}}\mathcal{B}_1\). \(e^{-[\mathcal{B}_2]\theta_2}\): 회전부분 \(R_z(-\theta_2)\), 병진은 SE(3) exp formula.

(이 계산은 길어서, 결과만 적는다 — MR Ch.5.1.2 예제 5.1과 같음.)

\(J_b\)의 일반 형태도 \(\omega\) 모두 \((0,0,1)\), \(v\) 부분이 \(\theta_2\)에 의존:

\(J_b(\theta) = \begin{bmatrix} 0 & 0 \\ 0 & 0 \\ 1 & 1 \\ L_1\sin\theta_2 & 0 \\ L_1\cos\theta_2 + L_2 & L_2 \\ 0 & 0 \end{bmatrix}\).

(MR의 결과와 일치. 학생은 직접 \(\mathrm{Ad}_{e^{-[\mathcal{B}_2]\theta_2}}\)을 계산해서 검증.)

### 예제 3. Singularity 분석

위 2R arm의 Jacobian \((\omega\) 부분 무시, planar에서 의미 있는 행만 추려서) reduced Jacobian:

\(J_{\text{red}}(\theta) = \begin{bmatrix} -L_1\sin\theta_1 - L_2\sin(\theta_1+\theta_2) & -L_2\sin(\theta_1+\theta_2) \\ L_1\cos\theta_1 + L_2\cos(\theta_1+\theta_2) & L_2\cos(\theta_1+\theta_2) \end{bmatrix}\) (이 form은 end-effector position에 대한 standard form, MR 또는 Spong 책).

\(\det = L_1 L_2 \sin\theta_2\). \(\theta_2 = 0\) 또는 \(\pi\)에서 \(\det = 0\) — singularity.

해석:
- \(\theta_2 = 0\): arm이 완전히 펼쳐진 자세. end-effector를 더 멀리 (반지름 방향)으로 보낼 수 없음. 그 방향이 “할 수 없는 방향”.
- \(\theta_2 = \pi\): arm이 접힌 자세. 비슷한 이유.

이 두 자세에서 IK는 ill-conditioned.

### 예제 4. Manipulability

위 reduced Jacobian의 \(JJ^T\) 행렬식 = \((L_1 L_2 \sin\theta_2)^2\). 이 값이 manipulability ellipsoid의 부피 제곱. \(\theta_2 = \pm \pi/2\)에서 최대 (가장 자유로움). \(\theta_2 = 0, \pi\)에서 0 (singular).

### 예제 5. Jacobian과 force

end-effector에 wrench \(\mathcal{F}_b = (0, 0, 0, 1, 0, 0)\) (body x 방향 1 N force, no moment). 필요한 joint torque?

\(\tau = J_b^T \mathcal{F}_b\). \(\mathcal{F}_b\)는 6-vector. \(J_b^T\)는 \(2 \times 6\) (2R arm). \(\tau = (J_b^T)\mathcal{F}_b\)의 각 성분:

\(\tau_1 = J_{b,1}^T \mathcal{F}_b = (0, 0, 1, L_1\sin\theta_2, L_1\cos\theta_2 + L_2, 0) \cdot (0, 0, 0, 1, 0, 0) = L_1\sin\theta_2\).
\(\tau_2 = J_{b,2}^T \mathcal{F}_b = (0, 0, 1, 0, L_2, 0) \cdot (0,0,0,1,0,0) = 0\).

해석: end-effector에 body x 방향 (즉 link 2 끝쪽의 “전방” 방향) 1 N를 가하려면, joint 1에 \(L_1\sin\theta_2\) Nm의 torque, joint 2는 0. \(\theta_2 = 0\) (펼친 자세)에서 \(\tau_1 = 0\) — “이 방향 force를 발생시키려면 무한대 torque” = singular의 다른 표현.

## 7. 구조적 해석

### (a) Jacobian = differential of FK in coordinates

\(F: T^n \to SE(3), \theta \mapsto T(\theta)\). \(dF_\theta: T_\theta T^n \to T_{T(\theta)} SE(3)\). 우리는 \(T_\theta T^n = \mathbb{R}^n\) (joint velocity), \(T_{T(\theta)} SE(3) \to \mathfrak{se}(3) = \mathbb{R}^6\) (body / space twist)로 옮기면 \(dF_\theta\)가 \(\mathbb{R}^n \to \mathbb{R}^6\)의 선형 사상 = 행렬 \(J\). 정확히 PoE의 differential.

### (b) Column이 “기하적 vector”

\(J_{s,i}\)는 “이 자세에서 joint \(i\)만 움직였을 때의 space twist”. 6-vector but **screw**임. 회전축의 방향 + 위치 + (prismatic이면 병진 방향). manipulability 분석 시 이 column이 “할 수 있는 운동”의 generator.

### (c) Space / Body 선택은 “어디서 볼 것인가”

같은 manipulator, 같은 \(\dot\theta\)에 대해 \(\mathcal{V}_s, \mathcal{V}_b\)는 다른 좌표. control law에 따라 선택. 보통 task description이 world frame이면 \(J_s\), end-effector tool 작업이면 \(J_b\).

### (d) Singularity는 differential의 rank drop

행렬판 rank-nullity의 manifold 사상 버전. **로봇의 singular configuration은 FK 사상의 critical point**. 이 자세에서 (1) end-effector velocity 일부가 불가능, (2) joint torque로 일부 wrench가 못 만들어짐, (3) IK가 발산 또는 multi-valued.

### (e) Geometric Jacobian vs Analytic Jacobian

이 노트에서 정의한 \(J_s, J_b\)는 “geometric Jacobian”. \(\mathcal{V}\)가 twist (6-vector). 일부 책의 “analytic Jacobian”은 end-effector position + Euler angle의 시간 미분으로 정의 — Euler 표현 의존적이고 singularity가 다름. **본 노트는 geometric만 다룬다.**

## 8. 로보틱스 응용

### Resolved-rate control

“이 twist로 end-effector를 움직이고 싶다” → \(\dot\theta = J^{\dagger}\mathcal{V}_d\) (pseudoinverse). 매 step 계산.

### Operational space control (Khatib)

task space dynamics를 직접 제어. end-effector의 \(M_x \ddot x = F_d\) 같은 식. \(M_x = (J M^{-1} J^T)^{-1}\) — joint space mass matrix를 task space로 옮기는 변환. Week 11.

### IK (Week 10)

목표 \(T_d\), 현재 \(T(\theta)\). error \(\xi = \log(T(\theta)^{-1}T_d)^\vee\). update \(\Delta\theta = J_b^{-1}\xi\) — Newton’s method on SE(3).

### Singularity avoidance

manipulability \(\sqrt{\det(JJ^T)}\)을 monitoring. 작아지면 secondary task로 \(\theta\)를 “좋은 configuration”으로 끌어당기는 cost 추가.

### Impedance control

end-effector force ↔ joint torque의 mapping을 \(\tau = J^T F\)로. Stiffness \(K_x\)를 \(\tau = J^T K_x J \dot\theta\) 형태로 joint space에서.

### Learning manipulability

“task-conditioned manipulability”를 학습 → 어떤 task에서 어떤 자세가 좋은지 학습 (Calinon et al.). \(J\)의 정보를 직접 활용.

## 9. 수학적 위치: 로봇 개념과 수학 개념의 매핑

| 로봇에서 본 개념 | 수학에서의 이름 | 왜 중요한가 |
|---|---|---|
| Jacobian \(J(\theta)\) | differential \(dF\)의 좌표 표현 | rank, kernel 등 일반 미분 이론 적용 |
| Space / Body Jacobian | left / right invariant version | 같은 differential의 frame 선택 |
| singular configuration | critical point of \(F\) | rank-nullity의 직접 결과 |
| manipulability ellipsoid | image of unit ball under \(dF\) | 사상의 “stretch factor” |
| \(\tau = J^T F\) | adjoint of \(dF\) (linear algebra dual) | virtual work = inner product duality |
| differential FK | smooth map between manifolds | smooth map의 미분 |

## 10. 미분기하 / 리만기하 연결

### Differential of smooth map

\(F: M \to N\) smooth. 각 점 \(p\)에서 \(dF_p: T_pM \to T_{F(p)}N\) 선형. 좌표를 잡으면 행렬 = Jacobian. 우리의 \(J(\theta)\)는 이 추상적 \(dF\)의 “coordinate 표현 + body 또는 space frame 선택”.

### Rank theorem (regular value)

\(dF_p\)가 onto (full rank) → \(p\)는 regular point. critical point 집합 = singular configuration. 일반적으로 측도 0 (대부분의 자세는 regular).

### Riemannian metric에서의 Manipulability

\(JJ^T\)를 “configuration space에서 end-effector space로의 metric pullback”으로 해석. \(\det(JJ^T) > 0\)이 “두 공간 사이의 등각 사상”의 조건과 비슷.

### Vector bundle structure (sidebar)

Tangent bundle \(TM = \bigsqcup_p T_pM\). FK map의 differential은 “tangent bundle 사이의 사상”. Lie group에서는 \(TG \cong G \times \mathfrak{g}\)로 trivializable. 이게 우리가 “Jacobian을 \(\mathfrak{se}(3) = \mathbb{R}^6\)에 값가지는 행렬로 적을 수 있는” 이유.

### Riemannian metric on configuration space (preview Week 11)

mass matrix \(M(\theta)\)가 configuration space의 metric. kinetic energy \(\frac{1}{2}\dot\theta^T M(\theta)\dot\theta\)가 Riemannian norm-squared. Jacobian이 이 metric을 end-effector space로 옮길 때 \(J M^{-1} J^T\) 같은 표현이 나옴 (Week 11 operational space).

## 11. 로봇러닝 연구 연결

- **Differentiable IK**: 학습 loop 안에서 IK를 풀어야 할 때, Jacobian-based iteration을 PyTorch / JAX로. backprop을 통해 “task loss → joint command”의 gradient.
- **VLA의 end-effector velocity head**: policy가 “6-vector twist”를 출력. 이걸 joint velocity로 변환할 때 \(J^\dagger\)이 들어감. 학습 시 \(J\)도 함께 (differentiable robot model).
- **Manipulability-aware RL**: reward에 \(\sqrt{\det(JJ^T)}\) term을 추가 → singularity 회피 학습.
- **Imitation from teleoperated demos**: teleoperator의 input이 end-effector twist일 때, 학습 시 task space에서 학습 후 실행 시 Jacobian으로 joint command.
- **Force-based control learning**: \(\tau = J^T F\)을 명시적으로 사용하는 policy. force feedback이 자연스럽게 들어옴.

## 12. 연습문제와 상세 풀이

### 문제 1. 3R planar arm Space Jacobian

Week 8 문제 1의 3R arm. Space Jacobian \(J_s(\theta)\)을 column-by-column으로 적어라.

**풀이.**
\(S_1 = ((0,0,1), 0)\), \(S_2 = ((0,0,1), (0, -L_1, 0))\), \(S_3 = ((0,0,1), (0, -L_1-L_2, 0))\).

\(J_{s,1} = S_1 = ((0,0,1), 0)\).

\(J_{s,2} = \mathrm{Ad}_{e^{[S_1]\theta_1}}S_2\). 위 2R 예제와 동일 형식: \(((0,0,1), (L_1\sin\theta_1, -L_1\cos\theta_1, 0))\).

\(J_{s,3} = \mathrm{Ad}_{e^{[S_1]\theta_1}e^{[S_2]\theta_2}}S_3\). 곱의 회전 \(R_z(\theta_1 + \theta_2)\). 곱의 병진 — 2R FK의 origin 이동 = \((L_1\sin\theta_1 \cdots)\) (자세히는 \((L_1(1-\cos\theta_1) - L_1\sin\theta_1\cdot\) hmm. 더 안전히 column별로 정확히 적자.):

PoE 곱의 결과: \(\text{(end of link 2)}\)의 위치. 그러나 \(S_3\)의 \(q_3 = (L_1+L_2, 0, 0)\)이고, 이를 conjugation한 새로운 “effective \(q_3\)” = current world position of joint 3’s axis through origin (link 1 + link 2가 \(\theta_1, \theta_1+\theta_2\)만큼 굽혀진 후) = \(R_z(\theta_1)(L_1, 0, 0) + R_z(\theta_1)R_z(\theta_2)(L_2, 0, 0)\) — 아니, joint 3은 link 2 끝에 있으므로 위치는 \(L_1\cos\theta_1 + L_2\cos(\theta_1+\theta_2), L_1\sin\theta_1 + L_2\sin(\theta_1+\theta_2), 0\). 단순화해서 \((x_3, y_3, 0)\).

\(J_{s,3}\)의 \(\omega = R_z(\theta_1+\theta_2)(0,0,1) = (0,0,1)\) (z 그대로). \(v\)의 일반 공식: 회전관절의 screw에서 \(v = -\omega \times q\). 현재 \(q = (x_3, y_3, 0)\). \(v = -(0,0,1) \times (x_3, y_3, 0) = (y_3, -x_3, 0)\).

따라서 \(J_{s,3} = ((0,0,1), (L_1\sin\theta_1 + L_2\sin(\theta_1+\theta_2), -L_1\cos\theta_1 - L_2\cos(\theta_1+\theta_2), 0))\).

(이 단축법 — “회전관절의 column = \((\hat\omega, -\hat\omega \times q_{\text{current}})\)” — 은 MR Ch.5의 “geometric” Jacobian column rule과 동일.)

### 문제 2. 3R singularity

위 3R의 reduced (planar position) Jacobian의 determinant를 \(\theta_2\)에 대해 적고 singularity 찾기.

**풀이.**
3R reduced Jacobian (position only, \(2\times 3\)) → \(JJ^T\)의 행렬식이 singularity 측도. 직접 계산보다 직관: 3R planar는 “arm이 펼쳐지거나 접혀서 end-effector 평면 위치에 도달 불가능한 지점”이 singularity. 그러나 3 joint > 2 DOF 위치 → manipulability가 거의 항상 양수, singularity 측면은 “null space 사용” 측면이 더 중요. (정확한 식은 MR §5.3 참고.)

### 문제 3. Body / Space transformation

\(J_s = \mathrm{Ad}_T J_b\)를 “same physical motion” 관점에서 보여라.

**풀이.**
\(\mathcal{V}_s = J_s \dot\theta = \mathrm{Ad}_T \mathcal{V}_b = \mathrm{Ad}_T J_b \dot\theta\). 모든 \(\dot\theta\)에 대해 성립 → \(J_s = \mathrm{Ad}_T J_b\) (행렬 등식). 즉 같은 \(\dot\theta\)에서 두 frame이 다른 좌표로 같은 “tangent vector at \(T\)”을 적은 것뿐.

### 문제 4. Resolved-rate IK iteration

목표 \(T_d\), 현재 \(\theta_k\), \(T_k = T(\theta_k)\). Body Jacobian을 사용해 한 step update를 적어라.

**풀이.**
error twist: \(\xi_b = \log(T_k^{-1}T_d)^\vee \in \mathbb{R}^6\) — body frame에서의 error.
update: \(\Delta\theta = J_b(\theta_k)^{\dagger}\xi_b\), \(\theta_{k+1} = \theta_k + \alpha \Delta\theta\) (\(\alpha\) = step size, 종종 1).

이 한 step이 Newton’s method on SE(3) (Week 10).

### 문제 5. \(\det(\mathrm{Ad}_T) = 1\) 증명 sketch

임의 \(T \in SE(3)\)에 대해 \(\det(\mathrm{Ad}_T) = 1\)임을 보여라.

**풀이.**
\(\mathrm{Ad}_T = \begin{bmatrix} R & 0 \\ [p]R & R \end{bmatrix}\). block lower triangular → \(\det = \det(R)\det(R) = 1 \cdot 1 = 1\) (\(R \in SO(3)\)이라 \(\det R = 1\)). ✓

이 사실의 의미: \(\mathrm{Ad}_T\)가 “volume-preserving” linear map on \(\mathfrak{se}(3) \cong \mathbb{R}^6\). 따라서 manipulability measure \(\sqrt{\det(JJ^T)}\)는 space frame이나 body frame에서 같음.

## 13. 다음 주와의 연결

이번 주: Jacobian의 정의, column 의미, singularity. 다음 주(Week 10)는 **manifold 위 optimization**으로 IK를 정식 정리.

- **Newton’s method on SE(3)**: \(\theta_{k+1} = \theta_k + J^{-1}\log(T_k^{-1}T_d)^\vee\) iteration.
- **Damped least-squares**: singularity 근처에서 \(J^T(JJ^T + \lambda I)^{-1}\)으로 정규화.
- **Multiple-objective IK**: pose objective + joint limit + manipulability. weighted Gauss-Newton.
- **Manifold optimization 일반론**: SE(3) 위의 목적함수를 tangent space로 linearize → step → exp으로 retract.

미리 풀어둘 것: 위 문제 4의 iteration을 종이에 적어보고, \(\alpha\)에 따른 수렴 / 발산을 직관적으로 생각해보기.
