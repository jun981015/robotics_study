# Week 8: Product of Exponentials Formula

## 1. 학습 목표

- 각 joint를 “하나의 screw axis와 운동량 \(\theta\)”로 표현하는 방식을 안다.
- Product of Exponentials (PoE) formula 공식을 space form과 body form 두 가지로 적을 수 있다.
- 단순 manipulator (2R planar, 3R spatial)에서 PoE FK를 손으로 계산할 수 있다.
- 같은 manipulator를 DH parameter로 적은 것과 PoE로 적은 것의 차이를 한 문장으로 말할 수 있다.
- PoE의 각 column이 “기하적으로 무엇을 의미하는지” (joint의 screw)를 안다.

## 2. Why this matters

manipulator forward kinematics (FK)는 “joint 각도 \(\theta = (\theta_1, \ldots, \theta_n)\)이 주어졌을 때 end-effector pose \(T(\theta) \in SE(3)\)을 계산하는” 함수다.

전통적으로 이건 Denavit–Hartenberg (DH) parameter 4개씩 link마다 정의하고, 그 변환들을 곱하는 방식으로 한다. DH는 동작하지만 단점들이 있다.

- 좌표계 설정 규칙이 복잡 (next joint axis를 어디에 놓을지에 여러 컨벤션).
- 각 link 변환이 “4개의 parameter”라는 임의적 표현.
- joint 추가/삭제 시 chain 전체를 다시 정의.
- velocity, Jacobian 유도가 비싸고 컨벤션 의존.

PoE는 모든 joint를 **하나의 screw axis (6-vector)와 그 위의 변위 \(\theta\)**로 표현한다. 그러면 FK가 “screw들의 exp을 차례로 곱한 식”이 된다.

- 임의의 frame을 선택해도 OK.
- 각 column이 기하적으로 명확.
- Jacobian이 그대로 떨어진다 (다음 주).
- screw axis를 “설계 도면”에서 직접 읽을 수 있다.

이 주차가 만지는 한 줄: **FK \(T(\theta) = e^{[S_1]\theta_1}\cdots e^{[S_n]\theta_n} M\)**. 이 한 줄을 안에서 밖으로 깊게.

## 3. 읽을 범위

- **Modern Robotics**: **Ch.4 전체**. 특히 §4.1 (PoE space form), §4.2 (PoE body form), §4.1.2 6R UR5 예제.
- **Barfoot**: 깊게 안 다루지만, §7.1.5의 SE(3) 표현이 도구.
- **Lee**: 안 펴도 된다.

## 4. 핵심 정의

### 정의 1. Joint screw axis (space form)

- **직관**: joint를 \(\theta\)만큼 움직였을 때 강체에 일어나는 운동을 “screw + amount”로 나눴을 때의 그 screw.
- **정의 (revolute joint)**: joint axis가 vector \(\hat\omega \in S^2\) 방향이고 그 axis 위의 한 점이 \(q \in \mathbb{R}^3\)일 때,
\[
S = \begin{bmatrix} \hat\omega \\ -\hat\omega \times q \end{bmatrix} \in \mathbb{R}^6.
\]
- **정의 (prismatic joint)**: 미끄러지는 방향이 \(\hat v\)일 때,
\[
S = \begin{bmatrix} 0 \\ \hat v \end{bmatrix} \in \mathbb{R}^6.
\]
- **로봇에서의 의미**: joint angle / displacement를 적분하면 그 운동이 \(\exp([S]\theta)\)로 표현됨.

### 정의 2. Zero configuration \(M\)

- **직관**: 모든 joint angle이 0일 때의 end-effector pose.
- **정의**: \(M = T(0) \in SE(3)\). 설계 도면에서 직접 읽거나, 특정 reference 자세에서 측정.
- **로봇에서의 의미**: PoE는 “이 reference 자세에서 시작해 joint들을 굽혀나가는” 식.

### 정의 3. PoE (Space form)

\[
T(\theta) = e^{[S_1]\theta_1} e^{[S_2]\theta_2} \cdots e^{[S_n]\theta_n} M.
\]

- 각 \(S_i\)는 **space frame**에서 적은 joint screw axis (zero configuration 기준).
- **로봇에서의 의미**: end-effector를 \(M\)에서 시작해 “joint 1부터 차례로 굽혀” 도달한 자세.

### 정의 4. PoE (Body form)

\[
T(\theta) = M e^{[\mathcal{B}_1]\theta_1} e^{[\mathcal{B}_2]\theta_2} \cdots e^{[\mathcal{B}_n]\theta_n}.
\]

- 각 \(\mathcal{B}_i\)는 **body frame** (end-effector frame at zero configuration)에서 본 joint screw.
- 같은 manipulator의 다른 표현.

### 정의 5. 두 form 사이 변환

\[
\mathcal{B}_i = \mathrm{Ad}_{M^{-1}} S_i, \quad S_i = \mathrm{Ad}_M \mathcal{B}_i.
\]

즉 zero configuration의 \(M\)이 두 frame 사이 변환 — Week 7 adjoint의 직접 응용.

## 5. 핵심 공식

### 공식 1. Revolute joint의 screw

axis 방향 \(\hat\omega\), axis 위의 점 \(q\):

\[
S = \begin{bmatrix} \hat\omega \\ -\hat\omega \times q \end{bmatrix} = \begin{bmatrix} \hat\omega \\ q \times \hat\omega \end{bmatrix}.
\]

(두 식 같은 것: \(-\hat\omega \times q = q \times \hat\omega\).)

해석: 회전축 방향 \(\hat\omega\), 그 축이 origin에서 \(q\)만큼 떨어졌으므로 회전 시 원점이 보는 추가 병진이 \(q \times \hat\omega\).

### 공식 2. Prismatic joint의 screw

axis 방향 \(\hat v\):

\[
S = \begin{bmatrix} 0 \\ \hat v \end{bmatrix}.
\]

### 공식 3. Single joint의 변환

\[
T_i(\theta_i) = e^{[S_i]\theta_i}.
\]

Week 6의 SE(3) exp formula를 그대로 사용.

### 공식 4. PoE space form

\[
T(\theta) = e^{[S_1]\theta_1} e^{[S_2]\theta_2} \cdots e^{[S_n]\theta_n} M.
\]

### 공식 5. PoE body form

\[
T(\theta) = M e^{[\mathcal{B}_1]\theta_1} e^{[\mathcal{B}_2]\theta_2} \cdots e^{[\mathcal{B}_n]\theta_n}.
\]

### 공식 6. Joint screw composition rule (multiple frames)

체인 중간에서 “현재 \(T\)”에 새로운 joint를 추가할 때, 그 joint의 screw가 어느 frame에서 정의되었는지를 확인하고 \(\mathrm{Ad}\)로 옮긴다. 자세한 형식화는 Week 9 (space / body Jacobian).

## 6. 손계산 예제

### 예제 1. 2R planar arm — 좌표 설정

두 회전 관절, 평면 위. link 길이 \(L_1, L_2\).

- joint 1: axis는 z 방향 (\(\hat\omega_1 = (0, 0, 1)\)), origin에 있음 (\(q_1 = (0, 0, 0)\)).
- joint 2: axis도 z, link 1 끝 (\(q_2 = (L_1, 0, 0)\)).
- zero configuration: end-effector at \((L_1 + L_2, 0, 0)\), orientation = identity. 따라서 \(M = \begin{bmatrix} I & (L_1 + L_2, 0, 0) \\ 0 & 1 \end{bmatrix}\).

### 예제 2. 2R planar arm — screws

\(S_1 = \begin{bmatrix} (0, 0, 1) \\ -(0,0,1) \times (0,0,0) \end{bmatrix} = \begin{bmatrix} (0,0,1) \\ (0,0,0) \end{bmatrix}\). 즉 origin에서 z축 회전.

\(S_2 = \begin{bmatrix} (0,0,1) \\ -(0,0,1) \times (L_1, 0, 0) \end{bmatrix} = \begin{bmatrix} (0,0,1) \\ (0, -L_1, 0) \end{bmatrix}\). 해석: joint 2의 z회전은 origin에서 \(L_1\) 떨어져 있으므로, world 원점에서 보면 “회전 + y 방향 \(-L_1\) 병진” (회전 단위당 \(L_1\)만큼 원점이 따라가는 효과).

### 예제 3. 2R planar arm — FK 손계산

\(\theta_1 = \pi/2, \theta_2 = 0\) 경우.

\(T(\theta) = e^{[S_1]\pi/2} e^{[S_2]\cdot 0} M = e^{[S_1]\pi/2} \cdot I \cdot M = e^{[S_1]\pi/2} M\).

\(e^{[S_1]\pi/2}\): \(S_1\)의 \(\omega = (0,0,1), v = 0\) → SE(3) exp의 “순수 회전” case → \(\begin{bmatrix} R_z(\pi/2) & 0 \\ 0 & 1 \end{bmatrix}\).

\(e^{[S_1]\pi/2}\cdot M = \begin{bmatrix} R_z(\pi/2) \cdot I & R_z(\pi/2)(L_1 + L_2, 0, 0) + 0 \\ 0 & 1 \end{bmatrix} = \begin{bmatrix} R_z(\pi/2) & (0, L_1 + L_2, 0) \\ 0 & 1 \end{bmatrix}\).

해석: 첫 joint만 90도 굽혔으니 end-effector가 (0, L_1+L_2, 0) 위치로 회전. 두 번째 joint는 안 굽혀서 link 2가 link 1과 일직선. 일치.

### 예제 4. 2R planar arm — 둘 다 굽힌 경우

\(\theta_1 = \pi/2, \theta_2 = \pi/2\).

\(e^{[S_2]\pi/2}\): \(S_2 = ((0,0,1), (0,-L_1, 0))\). SE(3) exp 공식의 일반 case. 회전 부분 \(R_z(\pi/2)\). translation 부분: \(G(\pi/2) v\) where \(G(\theta) = I\theta + (1-\cos\theta)[\hat\omega] + (\theta - \sin\theta)[\hat\omega]^2\). \(\theta = \pi/2\). \([\hat z]^2 = \text{diag}(-1, -1, 0)\).

\(G(\pi/2) = (\pi/2)I + (1)[\hat z] + (\pi/2 - 1)[\hat z]^2 = \begin{bmatrix} (\pi/2) - (\pi/2 - 1) & -1 & 0 \\ 1 & (\pi/2) - (\pi/2 - 1) & 0 \\ 0 & 0 & \pi/2 \end{bmatrix} = \begin{bmatrix} 1 & -1 & 0 \\ 1 & 1 & 0 \\ 0 & 0 & \pi/2 \end{bmatrix}\).

\(G(\pi/2)v = \begin{bmatrix} 1 & -1 & 0 \\ 1 & 1 & 0 \\ 0 & 0 & \pi/2 \end{bmatrix}(0, -L_1, 0) = (L_1, -L_1, 0)\).

\(e^{[S_2]\pi/2} = \begin{bmatrix} R_z(\pi/2) & (L_1, -L_1, 0) \\ 0 & 1 \end{bmatrix}\).

\(e^{[S_1]\pi/2}\)는 위와 같음.

곱: \(e^{[S_1]\pi/2} e^{[S_2]\pi/2}\)의 회전 = \(R_z(\pi/2) R_z(\pi/2) = R_z(\pi)\). 병진 = \(R_z(\pi/2)(L_1, -L_1, 0) + 0 = (L_1, L_1, 0)\).

\(\cdot M\): 회전 = \(R_z(\pi)\), 병진 = \(R_z(\pi)(L_1+L_2, 0, 0) + (L_1, L_1, 0) = (-(L_1+L_2), 0, 0) + (L_1, L_1, 0) = (-L_2, L_1, 0)\).

해석: link 1이 y 방향, link 2가 \(\theta_2 = \pi/2\) 굽혀서 link 1에 수직. link 1이 (0, L_1, 0) 끝에 도달, 그 끝에서 \(-x\) 방향으로 \(L_2\) → \((-L_2, L_1, 0)\). 일치. (orientation은 \(R_z(\pi)\) = 180도 돌아간 자세.)

### 예제 5. 같은 arm을 body form으로

\(M\)을 이미 알고 있다. body screw \(\mathcal{B}_i = \mathrm{Ad}_{M^{-1}}S_i\).

\(M^{-1} = \begin{bmatrix} I & -(L_1 + L_2, 0, 0) \\ 0 & 1 \end{bmatrix}\). \(\mathrm{Ad}_{M^{-1}} = \begin{bmatrix} I & 0 \\ [-(L_1+L_2, 0, 0)]I & I \end{bmatrix}\).

\(\mathcal{B}_1 = \mathrm{Ad}_{M^{-1}}S_1 = \mathrm{Ad}_{M^{-1}}((0,0,1), 0) = ((0,0,1), [-(L_1+L_2, 0, 0)](0,0,1)) = ((0,0,1), (0, L_1+L_2, 0))\). 해석: end-effector frame에서 보면 joint 1의 회전축은 (0,0,1) (이 frame과 z 정렬), 그 축이 end-effector에서 \(L_1+L_2\) 떨어져 있어 회전 단위당 \(L_1+L_2\) 만큼의 추가 병진을 일으킴.

\(\mathcal{B}_2 = \mathrm{Ad}_{M^{-1}}S_2 = \mathrm{Ad}_{M^{-1}}((0,0,1), (0,-L_1,0)) = ((0,0,1), (0, -L_1, 0) + (0, L_1+L_2, 0)) = ((0,0,1), (0, L_2, 0))\). 해석: joint 2의 회전축은 end-effector 자체에서 \(L_2\) 떨어진 곳.

body form FK: \(T(\theta) = M e^{[\mathcal{B}_1]\theta_1}e^{[\mathcal{B}_2]\theta_2}\). 위 space form과 같은 결과를 줘야 함 — 학생 손에 맡기는 검증.

## 7. 구조적 해석

### (a) PoE 각 항이 “한 joint의 운동 한 단위”

\(e^{[S_i]\theta_i}\)는 “joint \(i\)를 \(\theta_i\)만큼 굽힌 결과 강체에 일어나는 운동”. SE(3)의 원소. **각 항 자체가 frame transform, 곱이 누적 transform.**

### (b) Order matters

\(e^{[S_1]\theta_1}e^{[S_2]\theta_2} \neq e^{[S_2]\theta_2}e^{[S_1]\theta_1}\) (일반적으로). 그래서 PoE는 “base에서 시작해 end-effector까지 순서대로 굽혀가는” 식. base side joint가 가장 바깥에 곱해진다.

### (c) Body form은 “순서 반대”

body form은 “end-effector 쪽 joint가 가장 안쪽”. \(M\)이 가장 왼쪽이고, 그 다음 base 쪽 joint screw가 곱해진다.

직관: space form은 “base 쪽 부터 굽혀나가는” 것을 따라가고, body form은 “end-effector frame 안에 머무는” 관점.

### (d) PoE는 DH에 비해 frame 선택이 자유

DH는 link frame의 위치 규칙이 엄격. PoE는 “space frame을 자유롭게 잡고, 각 joint screw만 그 frame에서 적으면 OK”. 그래서 코드에서 DH보다 직관적이고 오류 적음.

### (e) Open chain의 product

모든 joint가 차례로 chain → PoE가 자연스럽게 적용. closed chain (parallel manipulator)에서는 “loop constraint” 추가 필요 (이 노트의 범위 밖).

## 8. 로보틱스 응용

### 임의의 6-DOF arm FK

UR5, Franka Panda, Kuka iiwa — 모두 6/7-DOF 회전관절 arm. 각 joint의 axis와 zero-config의 한 점이 design spec에 있음. PoE에서 screw 6개/7개를 그대로 적어 FK 함수 한 줄.

### Mobile manipulator

base는 SE(2) 위 wheeled, 그 위에 arm. 전체 FK = base pose × arm FK. base pose도 PoE처럼 “wheel screw들의 적분”으로 표현 가능 (Week 13 nonholonomic은 이 스터디 밖).

### Articulated humanoid

MIT Atlas, Boston Dynamics — 수십 개 관절. PoE가 그대로 적용. 각 link의 screw axis 가져와 product 한 번에.

### Differentiable robot model (PyTorch, JAX)

PoE 자체가 “행렬 곱과 exp”뿐이므로 미분 가능. backpropagation을 통해 joint angle ↔ end-effector loss의 gradient를 자연스럽게 계산.

### Learning-based system identification

joint screw 자체가 학습 parameter일 수 있다 (\(\omega_i, q_i\)를 학습). MR Ch.4 예제는 fixed parameter지만, learning에서는 spec uncertainty를 PoE 안에 흡수.

## 9. 수학적 위치: 로봇 개념과 수학 개념의 매핑

| 로봇에서 본 개념 | 수학에서의 이름 | 왜 중요한가 |
|---|---|---|
| joint screw \(S_i\) | element of \(\mathfrak{se}(3)\) | tangent space의 한 점 |
| joint motion \(e^{[S_i]\theta_i}\) | one-parameter subgroup of SE(3) | 자연스러운 “단일 변수 운동” |
| FK as PoE | product in Lie group | 비가환 group 위의 누적 |
| zero configuration \(M\) | base point on SE(3) | reference frame |
| space ↔ body form 변환 | adjoint by \(M\) | Week 7의 직접 응용 |
| joint axis from design spec | screw axis = one-param subgroup의 generator | hardware spec ↔ math 사상 |

## 10. 미분기하 / 리만기하 연결

### One-parameter subgroup

각 \(e^{[S_i]\theta_i}\)는 SE(3)의 one-parameter subgroup. 즉 \(\theta \mapsto \exp([S]\theta)\)는 \(\mathbb{R} \to SE(3)\)의 매끄러운 group homomorphism. SE(3) 위의 자연스러운 “직선”.

### Product of one-parameter subgroups

PoE = 여러 one-parameter subgroup의 곱. 일반적으로 결과는 single one-param subgroup이 아님 (비가환성 때문). 다만 “모든 \(T \in SE(3)\)이 어떤 PoE로 표현된다”는 사실은 \(SE(3)\)의 reachability에서 자연스러움.

### Configuration → SE(3) map

\(F: T^n \to SE(3), \theta \mapsto T(\theta)\)는 smooth map. \(F\)의 differential = Jacobian = Week 9.

### Closed-form vs numerical

PoE의 각 \(e^{[S_i]\theta_i}\)가 closed-form (SE(3) exp formula). 따라서 FK 자체가 closed-form. 수치 적분 안 필요.

### Discrete-time vs continuous-time

만약 joint들이 동시에 움직이면 “순간 motion이 단일 screw 아님”. PoE는 그 운동의 “좌표화”이지 “순간 운동의 표현”이 아님. 순간 운동 = Jacobian × joint velocity = Week 9.

## 11. 로봇러닝 연구 연결

- **Differentiable FK in PyTorch**: PoE를 autograd가 받아들이는 행렬 곱으로 짜면 inverse kinematics, motion optimization을 backprop으로. iKin / PyTorch3D / theseus 등이 비슷한 접근.
- **Learning manipulator dynamics**: PoE FK는 fixed이고, dynamics parameter (\(M(\theta), C\)) 만 학습. structure-preserving learning.
- **Imitation learning의 “joint→pose” 변환**: demonstration이 joint trajectory일 때, PoE로 SE(3) trajectory를 도출하여 task-space loss로 학습 가능.
- **Sim-to-real with kinematic mismatch**: simulator와 real robot의 joint screw가 약간 다르다고 가정. PoE의 \(S_i\)를 randomize → real에 robust한 policy.
- **Bayesian PoE**: \(S_i\)에 prior를 두고 demonstration으로 posterior. system identification의 Bayesian 버전.

## 12. 연습문제와 상세 풀이

### 문제 1. 3R planar arm

세 회전 관절, 모두 z축, link 길이 \(L_1, L_2, L_3\). screws와 \(M\)을 적어라.

**풀이.**
\(S_1 = ((0,0,1), (0,0,0))\). \(S_2 = ((0,0,1), -(0,0,1)\times(L_1,0,0)) = ((0,0,1), (0, -L_1, 0))\). \(S_3 = ((0,0,1), -(0,0,1)\times(L_1+L_2, 0, 0)) = ((0,0,1), (0, -L_1-L_2, 0))\). \(M = \begin{bmatrix} I & (L_1+L_2+L_3, 0, 0) \\ 0 & 1 \end{bmatrix}\).

### 문제 2. RR with axes orthogonal

joint 1: x축, origin. joint 2: y축, origin에서 z 방향으로 \(L\). \(S_1, S_2\) 적기.

**풀이.**
\(S_1 = ((1,0,0), -(1,0,0)\times(0,0,0)) = ((1,0,0), 0)\).
\(S_2 = ((0,1,0), -(0,1,0)\times(0,0,L)) = ((0,1,0), -(L, 0, 0))\). (\((0,1,0)\times(0,0,L) = (L, 0, 0)\), 따라서 -that = \((-L, 0, 0)\)).

### 문제 3. Body screw 변환 예제

문제 1의 3R arm. \(M = (I, (L_1+L_2+L_3, 0, 0))\). \(\mathcal{B}_3\)을 \(\mathrm{Ad}_{M^{-1}}\)로 계산하라.

**풀이.**
\(M^{-1} = (I, -(L_1+L_2+L_3, 0, 0))\). \(\mathrm{Ad}_{M^{-1}}\)의 하위 좌 block: \([-q]\), \(q = (L_1+L_2+L_3, 0, 0)\). \(\mathcal{B}_3 = \mathrm{Ad}_{M^{-1}}S_3 = ((0,0,1), -[q](0,0,1) + (0, -L_1-L_2, 0)) = ((0,0,1), (0, L_1+L_2+L_3, 0) + (0, -L_1-L_2, 0)) = ((0,0,1), (0, L_3, 0))\). 일치 (end-effector frame에서 joint 3는 \(L_3\) 떨어진 곳에서 z축 회전).

(\([q](0,0,1)\)을 계산: \([q]\)의 column 3은 \([q]\cdot e_3\). \(q = (q_1, 0, 0)\), \([q] = \begin{bmatrix} 0 & 0 & 0 \\ 0 & 0 & -q_1 \\ 0 & q_1 & 0 \end{bmatrix}\). \([q]e_3 = (0, -q_1, 0)\). 따라서 \(-[q]e_3 = (0, q_1, 0)\). 즉 \(\mathcal{B}_3 = ((0,0,1), (0, q_1 - L_1 - L_2, 0)) = ((0,0,1), (0, L_3, 0))\). ✓)

### 문제 4. Order matters

위 2R arm에서 \(e^{[S_1]\theta_1}e^{[S_2]\theta_2}M\)과 \(e^{[S_2]\theta_2}e^{[S_1]\theta_1}M\)이 \(\theta_1 = \theta_2 = \pi/2\)에서 다른 결과를 줌을 확인.

**풀이.**
정직 PoE: 위 예제 4의 결과 = end-effector at \((-L_2, L_1, 0)\), orientation \(R_z(\pi)\).

“swap된” 곱 \(e^{[S_2]\pi/2}e^{[S_1]\pi/2}M\): \(e^{[S_1]\pi/2}M = (R_z(\pi/2), (0, L_1+L_2, 0))\). 이걸 \(e^{[S_2]\pi/2}\)에 곱 (왼쪽으로):

\(e^{[S_2]\pi/2} = (R_z(\pi/2), (L_1, -L_1, 0))\) (예제 4에서 계산했음).

곱의 회전 = \(R_z(\pi/2)R_z(\pi/2) = R_z(\pi)\). 병진 = \(R_z(\pi/2)(0, L_1+L_2, 0) + (L_1, -L_1, 0) = (-(L_1+L_2), 0, 0) + (L_1, -L_1, 0) = (-L_2, -L_1, 0)\).

vs 정직 PoE 결과 \((-L_2, L_1, 0)\). 다르다. order matters.

(swap된 곱은 “물리적으로 다른 운동” — joint 2를 먼저 굽히고 joint 1을 굽히는 일반 다른 manipulator인 셈.)

### 문제 5. Differentiable PoE 미분

\(\partial T(\theta)/\partial \theta_1\)을 PoE space form에서 chain rule로 표현하라.

**풀이.**
\(\partial T / \partial \theta_1 = [S_1] e^{[S_1]\theta_1}e^{[S_2]\theta_2}\cdots M = [S_1] T(\theta)\) — 즉 \(\dot T\)와 같은 형태.

space twist 표현: \([\mathcal{V}_s] = [S_1] \dot\theta_1\) when only \(\theta_1\) moves. 일반적으로 모든 joint movement: \([\mathcal{V}_s] = \sum_i [S_i^{\text{current}}]\dot\theta_i\), where \(S_i^{\text{current}}\)는 “current configuration까지의 PoE 부분에 conjugated된 screw” — 이게 다음 주 (Week 9) **space Jacobian의 column**.

## 13. 다음 주와의 연결

이번 주: FK가 \(T(\theta) = e^{[S_1]\theta_1}\cdots e^{[S_n]\theta_n}M\). 다음 주(Week 9): **이 FK를 \(\theta\)로 미분하면 무엇이 나오는가** = Jacobian.

- **Space Jacobian** \(J_s(\theta)\): \(\mathcal{V}_s = J_s(\theta)\dot\theta\), \(J_s \in \mathbb{R}^{6\times n}\).
- **Body Jacobian** \(J_b(\theta)\): \(\mathcal{V}_b = J_b(\theta)\dot\theta\).
- 각 column의 기하적 의미 = “현 configuration에서 joint \(i\)의 screw”.
- \(J_s = \mathrm{Ad}_T J_b\) (Week 7의 adjoint).

미리 풀어둘 것: 위 문제 5의 결과를 모든 joint에 일반화. 즉 “\(\dot T = \dot \theta_1 \cdot [S_1] T + \dot\theta_2 \cdot e^{[S_1]\theta_1} [S_2] e^{-[S_1]\theta_1} T + \cdots\)” 같은 식을 자신의 손으로 적어보기.
