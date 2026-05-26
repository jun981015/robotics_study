# Week 5: SE(3): Homogeneous Transform과 Pose Composition

## 1. 학습 목표

- \(SE(3)\)의 정의와 \(SO(3) \ltimes \mathbb{R}^3\)이라는 semidirect product 구조를 안다.
- homogeneous transform \(T = \begin{bmatrix} R & p \\ 0 & 1 \end{bmatrix}\)을 자유롭게 다룬다 — 곱, 역, point 변환.
- \(SE(3)\)이 manifold이자 Lie group이고 자유도 6임을 확인한다.
- 두 pose의 합성 \(T_1 T_2\)의 의미를 “frame composition”으로 정확히 말한다.
- pose의 inverse가 “관점 뒤집기”라는 의미를 갖는다는 것을 안다.

## 2. Why this matters

지금까지 우리는 회전만 다뤘다. 그런데 로봇이 “어디 있는지”에는 회전뿐 아니라 **위치**도 들어간다.

- arm end-effector: 위치 \(p\) + 회전 \(R\).
- camera: 위치 + 보는 방향.
- mobile robot: 위치 + heading.

이 두 정보를 하나의 객체로 묶어서 다루는 것이 \(SE(3)\) (3D)과 \(SE(2)\) (planar)의 본질이다.

왜 굳이 묶어야 하나? 두 frame을 연결하는 “변환”이 단순한 곱셈으로 표현되기 위해. 즉:

- world → base: \(T_{wb}\).
- base → end-effector: \(T_{be}\).
- world → end-effector: \(T_{we} = T_{wb}T_{be}\).

이 “체인룰”이 SE(3)의 group 곱셈이 자연스럽게 처리한다. URDF, ROS의 tf tree, FK / IK, scene graph, SLAM의 pose graph — 모두 이 한 줄 위에 올라간다.

이번 주는 “SE(3)는 회전 + 위치를 한 번에 다루는 group이고, 그 group 곱셈이 frame composition이다”라는 한 줄을 손에 익힌다. 다음 주(Week 6)에 그 위의 tangent space \(\mathfrak{se}(3)\) = twist를 다룬다.

## 3. 읽을 범위

- **Modern Robotics**: Ch.3.3.1 “Homogeneous Transformation Matrices”, Ch.3.3.2 도입부.
- **Barfoot**: §6.3, §7.1.5 (SE(3) 정의).
- **Lee**: 7장 Lie group 정의 부분, 필요할 때만.

## 4. 핵심 정의

### 정의 1. Special Euclidean Group \(SE(3)\)

- **직관**: rigid motion (rotation + translation)의 집합.
- **정의**:
\[
SE(3) = \left\{ T = \begin{bmatrix} R & p \\ 0^T & 1 \end{bmatrix} : R \in SO(3),\ p \in \mathbb{R}^3 \right\} \subset \mathbb{R}^{4\times 4}.
\]
- **로봇에서의 의미**: pose의 표준 표현. world frame ↔ body frame 변환, robot base ↔ end-effector 변환 등 모든 frame 변환의 “일등 시민”.

### 정의 2. Group operation

- **정의**: \(T_1 T_2\)는 행렬 곱셈.

\[
T_1 T_2 = \begin{bmatrix} R_1 R_2 & R_1 p_2 + p_1 \\ 0 & 1 \end{bmatrix}.
\]

- **로봇에서의 의미**: frame composition. \(T_{ab}T_{bc} = T_{ac}\).

### 정의 3. Inverse

\[
T^{-1} = \begin{bmatrix} R^T & -R^T p \\ 0 & 1 \end{bmatrix}.
\]

- **로봇에서의 의미**: \(T_{ab}^{-1} = T_{ba}\). 즉 “관점 뒤집기”. body에서 본 world 좌표 ↔ world에서 본 body 좌표.

### 정의 4. Homogeneous coordinates of a point

3D 점 \(x \in \mathbb{R}^3\)을 \([x; 1] \in \mathbb{R}^4\)로 적으면

\[
T \begin{bmatrix} x \\ 1 \end{bmatrix} = \begin{bmatrix} Rx + p \\ 1 \end{bmatrix}.
\]

“\(x\)를 변환된 frame에서 본 좌표로 옮긴다”. 점의 frame 변환이 그저 행렬 곱이라는 사실.

### 정의 5. Semidirect product 구조

\[
SE(3) \cong SO(3) \ltimes \mathbb{R}^3.
\]

여기서 \(\ltimes\)는 “정규부분군 \(\mathbb{R}^3\)에 \(SO(3)\)이 action으로 작용”. 곱셈 규칙:
\((R_1, p_1)(R_2, p_2) = (R_1R_2, R_1p_2 + p_1)\). 즉 위치 부분은 그냥 더하는 게 아니라 “먼저 회전 + 더한다”.

이 “단순 곱이 아니다”라는 사실이 SE(3)을 흥미롭게 만든다.

## 5. 핵심 공식

### 공식 1. SE(3) composition

\[
\begin{bmatrix} R_1 & p_1 \\ 0 & 1 \end{bmatrix} \begin{bmatrix} R_2 & p_2 \\ 0 & 1 \end{bmatrix} = \begin{bmatrix} R_1 R_2 & R_1 p_2 + p_1 \\ 0 & 1 \end{bmatrix}.
\]

### 공식 2. Inverse

\[
T^{-1} = \begin{bmatrix} R^T & -R^T p \\ 0 & 1 \end{bmatrix}.
\]

검증: \(T T^{-1} = \begin{bmatrix} R R^T & -R R^T p + p \\ 0 & 1 \end{bmatrix} = \begin{bmatrix} I & 0 \\ 0 & 1 \end{bmatrix}\). ✓

### 공식 3. Frame chain

\[
T_{ac} = T_{ab} T_{bc}, \quad T_{ba} = T_{ab}^{-1}.
\]

세 frame이 있을 때 “a에서 c로 가는 변환은, a에서 b로 가고 다시 b에서 c로 가는 것의 곱”. URDF, tf2의 모든 변환이 이 한 줄.

### 공식 4. 점의 변환

\(p\)가 \(b\) frame에서의 좌표일 때, \(a\) frame에서의 좌표는

\[
p_a = R_{ab} p_b + t_{ab} = T_{ab} \cdot p_b \text{ (in homogeneous)}.
\]

### 공식 5. Adjoint of SE(3) (preview)

Week 7에서 본격적으로 다루지만 식 자체는 미리:

\[
\mathrm{Ad}_T = \begin{bmatrix} R & 0 \\ [p]R & R \end{bmatrix} \in \mathbb{R}^{6\times 6}.
\]

twist (Week 6)의 frame 변환에 쓰인다.

### 공식 6. SE(3) 자유도

\[
\dim SE(3) = 6 = 3 + 3.
\]

회전 3, 병진 3.

## 6. 손계산 예제

### 예제 1. 두 SE(3) 합성

\(T_1 = \begin{bmatrix} R_z(\pi/2) & (1, 0, 0) \\ 0 & 1 \end{bmatrix}\), \(T_2 = \begin{bmatrix} I & (1, 0, 0) \\ 0 & 1 \end{bmatrix}\) (frame 1 기준에서 x로 1 이동).

\(T_1 T_2 = \begin{bmatrix} R_z(\pi/2) & R_z(\pi/2)(1,0,0) + (1,0,0) \\ 0 & 1 \end{bmatrix}\).

\(R_z(\pi/2)(1,0,0) = (0, 1, 0)\). 따라서

\(T_1 T_2 = \begin{bmatrix} R_z(\pi/2) & (1, 1, 0) \\ 0 & 1 \end{bmatrix}\).

해석: world에서 보면 frame 1은 \((1,0,0)\)에 있고 z로 90도 회전. 그 frame 안에서 “x 방향으로 1”은 world에서는 “y 방향으로 1”. 결국 frame 1의 원점에서 y로 1 더 간 위치 \((1, 1, 0)\). 일치.

### 예제 2. Pose inverse

\(T = \begin{bmatrix} R & p \\ 0 & 1 \end{bmatrix}\)에서 \(R = R_z(\pi/2)\), \(p = (1, 2, 0)\).

\(T^{-1} = \begin{bmatrix} R^T & -R^T p \\ 0 & 1 \end{bmatrix}\). \(R^T = R_z(-\pi/2)\), \(R^T p = R_z(-\pi/2)(1, 2, 0) = (2, -1, 0)\). 따라서 \(-R^T p = (-2, 1, 0)\).

\(T^{-1} = \begin{bmatrix} R_z(-\pi/2) & (-2, 1, 0) \\ 0 & 1 \end{bmatrix}\).

검증: \(T T^{-1}\)의 회전부분 = \(R R^T = I\) ✓. 병진 = \(R(-R^T p) + p = -p + p = 0\) ✓.

### 예제 3. 점의 frame 변환

\(T_{ab} = T_1\) (예제 1), 점 \(p_b = (0, 0, 0)\) (frame b의 원점) → \(p_a = R_1 \cdot 0 + (1,0,0) = (1, 0, 0)\). 예상대로 “frame b의 원점은 frame a에서 \((1,0,0)\)에 있다”.

점 \(p_b = (1, 0, 0)\) → \(p_a = R_z(\pi/2)(1,0,0) + (1,0,0) = (0,1,0) + (1,0,0) = (1, 1, 0)\). 즉 “frame b에서 x로 1만큼 떨어진 점은 frame a에서 \((1,1,0)\)에 있다”. 예제 1의 결과와 일관.

### 예제 4. Frame chain

URDF 같은 상황: \(T_{wb}\) (world → base), \(T_{be}\) (base → end-effector). \(T_{we} = T_{wb}T_{be}\). end-effector pose가 world frame에서 어떻게 보이는지를 한 번에.

수치 예: \(T_{wb} = \begin{bmatrix} I & (5, 0, 0) \\ 0 & 1 \end{bmatrix}\) (base가 world 원점에서 x로 5만큼 떨어져 있다), \(T_{be} = \begin{bmatrix} R_y(\pi/2) & (0, 0, 1) \\ 0 & 1 \end{bmatrix}\) (base 기준 z로 1 위쪽, y축 회전).

\(R_{we} = I \cdot R_y(\pi/2) = R_y(\pi/2)\). \(p_{we} = I \cdot (0,0,1) + (5,0,0) = (5, 0, 1)\). end-effector는 world에서 \((5, 0, 1)\)에 있고 y축 회전된 자세.

### 예제 5. Composition은 비가환

\(T_1 T_2\)와 \(T_2 T_1\)이 일반적으로 다르다는 것을 예제 1의 \(T_1, T_2\)에서 확인.

\(T_2 T_1 = \begin{bmatrix} R_z(\pi/2) & (1, 0, 0) + (1, 0, 0) \\ 0 & 1 \end{bmatrix} = \begin{bmatrix} R_z(\pi/2) & (2, 0, 0) \\ 0 & 1 \end{bmatrix}\) — 회전이 위치에 영향 안 주는 단순 더하기. 예제 1의 \(T_1 T_2\)와 다르다 (\((1, 1, 0)\) vs \((2, 0, 0)\)).

해석: 회전과 병진의 “순서”가 다르면 다른 pose. 자명하지만 자주 까먹는 사실.

## 7. 구조적 해석

### (a) SE(3)는 \(SO(3) \times \mathbb{R}^3\)이 아니라 \(SO(3) \ltimes \mathbb{R}^3\)

단순 곱 (\(\times\))이면 \((R_1, p_1)(R_2, p_2) = (R_1R_2, p_1 + p_2)\). 그러나 실제 SE(3)은 \(p_1 + R_1 p_2\). **회전이 위치를 “돌린다”**라는 사실이 semidirect product의 \(\ltimes\) 기호의 의미. 이게 \(R_1 p_2\) 부분.

만약 두 frame의 origin을 옮기는 과정에서 “회전이 미리 끼어드는” 것을 무시하면 (i.e. 단순 곱), URDF에서 multi-link arm의 base ↔ end-effector chain이 절대 맞지 않게 된다.

### (b) Frame 표기법의 일관성

이 노트 (MR convention): \(T_{ab}\)는 “frame a에서 본 frame b의 pose”, 즉 \(\mathbf{x}_a = T_{ab}\mathbf{x}_b\) (b 좌표 → a 좌표). 즉 “a에 standing, 보고 있는 frame은 b”라는 의미. 일관되게 쓰면 chain rule이 깨끗하게 작동.

다른 책 (특히 일부 SLAM 책)은 반대 컨벤션을 쓴다 — 항상 명시.

### (c) Pose는 group 위의 점, pose 차이는 tangent space

pose 자체는 \(T \in SE(3)\). 두 pose의 차이는 \(T_1^{-1}T_2 \in SE(3)\) — 여전히 group 원소. 이걸 “vector”로 만들려면 log map (Week 6).

### (d) \(4 \times 4\)인 이유

vector + 1을 추가해서 \([x; 1]\)로 만드는 트릭. translation도 행렬 곱 안에 들어오게 된다. 이게 “affine map = linear map on extended space”의 standard trick. computer graphics와 동일.

### (e) Subgroup 구조

- 회전만: \(SE(3)\)의 부분군 \(SO(3) = \{T : p = 0\}\).
- 병진만: \(\{T : R = I\} \cong \mathbb{R}^3\).
- 둘 다 SE(3)의 부분군.

## 8. 로보틱스 응용

### Manipulator FK (Week 8)

각 link의 transform을 \(T_1, T_2, \ldots, T_n\)으로 나타내고 곱해서 end-effector pose 도출. PoE formula의 출발.

### tf2 / ROS frame tree

ROS의 tf는 본질적으로 SE(3) 변환의 tree. listener는 임의의 두 frame 사이 변환을 chain rule로 계산.

### Camera projection

camera frame에서 world frame으로의 변환 \(T_{cw}\), 이후 intrinsic으로 projection. SLAM의 “camera pose estimation”이 바로 이 \(T_{cw} \in SE(3)\) 추정.

### Mobile robot navigation

robot pose \(T_{wr} \in SE(3)\). 목표 \(T_{wg} \in SE(3)\). “이 두 pose의 차이”가 path planning과 control의 입력.

### Imitation learning의 SE(3) trajectory

demonstration이 end-effector pose의 시퀀스로 주어질 때, \(T_t \in SE(3)\). 학습 모델이 “다음 \(T_{t+1}\) 또는 delta \(T_t^{-1}T_{t+1}\)”을 예측.

## 9. 수학적 위치: 로봇 개념과 수학 개념의 매핑

| 로봇에서 본 개념 | 수학에서의 이름 | 왜 중요한가 |
|---|---|---|
| pose \(T = (R, p)\) | element of Lie group \(SE(3)\) | 매끄러운 group operation 보장 |
| pose composition \(T_1 T_2\) | group multiplication | frame chain의 본체 |
| frame inverse \(T^{-1}\) | group inverse | 관점 뒤집기, frame 변환 |
| URDF의 frame tree | sequence of SE(3) elements | 곱셈으로 chain rule |
| pose “차이” \(T_1^{-1}T_2\) | left-invariant difference | 다음 주 (Week 6)의 log of SE(3) |
| 회전이 위치를 돌린다 | semidirect product \(SO(3) \ltimes \mathbb{R}^3\) | 단순 곱이 아닌 이유 |

## 10. 미분기하 / 리만기하 연결

\(SE(3)\)은 다음 객체로 정리된다.

1. **Lie group of dimension 6**. \(\mathbb{R}^{4\times 4}\)의 부분 manifold.
2. **Non-compact**. 병진 \(p \in \mathbb{R}^3\)이 무한히 갈 수 있어서 SO(3)와 달리 compact 아님.
3. **\(SO(3) \ltimes \mathbb{R}^3\)의 semidirect product**. group 구조가 직접 곱이 아님.

수학적 핵심:

> **\(SE(3)\)의 identity tangent space \(\mathfrak{se}(3)\)는 6차원 vector space이고, “twist”라 부른다. 다음 주에 본격적으로 다룬다.**

### Bi-invariant metric의 부재

\(SE(3)\)은 bi-invariant Riemannian metric을 갖지 않는다 (compactness 없으면 일반적으로 어려움). 그래서 “회전과 병진의 weight를 어떻게 잡을지”에는 자연스러운 답이 없고, task-specific하게 정해진다 (Week 11 task-space control, Week 12 information matrix).

### Subgroup 구조의 의미

\(SO(3) \subset SE(3)\): rotation-only motion. \(\mathbb{R}^3 \subset SE(3)\): translation-only motion. 이 두 부분군의 “합”이 SE(3) 전체는 아니다 (semidirect 곱이라서). 그렇기 때문에 “단순히 R과 p를 따로 다루는 알고리즘”이 종종 손해를 본다.

## 11. 로봇러닝 연구 연결

- **End-to-end SE(3) pose regression**: 카메라 pose나 6D 객체 pose를 직접 출력. 종종 \(R\)과 \(p\)를 두 head로 분리해서 학습 — semidirect 구조를 명시적으로 인식.
- **VLA의 action representation**: end-effector delta pose \(\Delta T\in SE(3)\). 출력 차원 6 (\(\xi \in \mathfrak{se}(3)\)) + exp으로 SE(3)에 올리는 형태가 표준.
- **Object pose estimation in manipulation**: 객체의 6D pose를 추정. data augmentation이 SE(3)의 group action으로 자연스럽게 정의됨.
- **Diffusion policy on SE(3)**: trajectory가 SE(3) 위의 curve. noise를 \(\mathfrak{se}(3)\)에서 더하고, denoiser는 6D vector를 출력 → exp으로 정정.
- **Equivariant manipulation policy**: 객체의 \(T_o\)에 SE(3) action을 가하면 policy의 output도 같은 방식으로 변환되는 구조 — frame composition을 정확히 이해해야 가능.

## 12. 연습문제와 상세 풀이

### 문제 1. Triangle composition

\(T_{ab}, T_{bc}, T_{ca}\)가 주어져 있고 closed loop을 이룬다 (\(T_{ab}T_{bc}T_{ca} = I\)). 이때 \(T_{ca} = (T_{ab}T_{bc})^{-1}\)임을 보여라.

**풀이.**
\(T_{ab}T_{bc}T_{ca} = I \Rightarrow T_{ca} = (T_{ab}T_{bc})^{-1} = T_{bc}^{-1}T_{ab}^{-1} = T_{cb}T_{ba}\). 즉 c → a로 가는 변환은 c → b → a를 연달아 한 것. frame chain의 일관성.

### 문제 2. Adjoint preview

\(T = \begin{bmatrix} R & p \\ 0 & 1 \end{bmatrix}\)에서 \(\mathrm{Ad}_T = \begin{bmatrix} R & 0 \\ [p]R & R \end{bmatrix}\)이라 정의했을 때, \(\mathrm{Ad}_{T^{-1}}\)을 계산하라.

**풀이.**
\(T^{-1} = (R^T, -R^T p)\). \(\mathrm{Ad}_{T^{-1}} = \begin{bmatrix} R^T & 0 \\ [-R^T p] R^T & R^T \end{bmatrix}\). 이를 \([R^T p]\)을 활용해 적으면 \([- R^T p] R^T = -[R^T p] R^T\). Week 7에서 본격 다룸.

### 문제 3. 두 frame 사이 거리

두 pose \(T_1, T_2 \in SE(3)\)의 “거리”를 단순 \(\|T_1 - T_2\|_F\)로 잡는 것의 문제점 두 가지를 지적하라.

**풀이.**
1. **단위 비교 불가**: rotation matrix entry는 \(\leq 1\)인 비율, position entry는 단위 길이 (m). 합치면 단위가 섞임.
2. **SO(3) 떠남**: difference \(T_1 - T_2\)는 SE(3)의 원소가 아님. SE(3) 위의 의미 있는 “거리”가 아님.

대안 (Week 6): \(\xi = \log(T_1^{-1}T_2)^\vee \in \mathbb{R}^6\), 이 벡터의 weighted norm \(\xi^T W \xi\)로 거리 정의.

### 문제 4. \(T_{wb}, T_{be}, T_{ew}\)의 관계

세 변환에 대해 \(T_{wb}T_{be}T_{ew} = I\)임을 보여라.

**풀이.**
\(T_{wb}T_{be} = T_{we}\). \(T_{we}T_{ew} = T_{ww} = I\). 따라서 곱은 \(I\). frame loop은 항상 identity.

### 문제 5. SE(3)의 자유도 9 - 6 = 3과의 비교

SO(3)는 “9개 - 6개 제약 = 3”이었다. SE(3)에서는?

**풀이.**
\(T \in \mathbb{R}^{4\times 4} = \mathbb{R}^{16}\). 제약: 마지막 행이 \((0, 0, 0, 1)\) → 4개, \(R^TR = I\)와 \(\det R = 1\) → 회전 부분에서 6개. 합치면 \(16 - (4 + 6) = 6\). SE(3) 자유도 6과 일치.

(보다 정확히는, \(T\)를 \(SO(3) \times \mathbb{R}^3\)로 parameterize하는 게 더 자연스럽지만, embedded count로도 6 나옴.)

## 13. 다음 주와의 연결

이번 주: SE(3)의 정의, group operation, inverse, point 변환. 다음 주(Week 6)는 **그 위의 tangent space \(\mathfrak{se}(3)\)**과 “twist”를 다룬다.

- twist \(\mathcal{V} = (\omega, v) \in \mathbb{R}^6\)의 정의.
- \(\dot T T^{-1}\), \(T^{-1}\dot T\)의 정체.
- screw motion: 모든 강체 운동은 screw axis + pitch로 표현 (Chasles의 정리).
- exp / log on SE(3), closed form.

미리 풀어둘 것: \(T(t) = \exp(t \xi^\wedge)\)을 가정하고 \(T(t)\)가 \(SE(3)\)에 머무는 것을 한 줄로 정리해 보기. (출발: \(T \in SE(3)\)의 마지막 행 \((0,0,0,1)\) 유지 조건.)
