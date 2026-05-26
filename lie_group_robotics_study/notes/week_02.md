# Week 2: Smooth Manifold, Chart, Tangent Space

## 1. 학습 목표

- “manifold”라는 단어의 정식 약식 정의를 안다. 적어도 “chart로 덮을 수 있는 공간”이라는 그림을 그릴 수 있다.
- chart, atlas, transition map의 역할을 이해하고 “좌표는 임시 도구”라는 관점을 갖는다.
- tangent space의 두 가지 직관 (velocity of curves, derivation)을 안다. 우리는 주로 “곡선의 속도” 직관을 쓴다.
- 한 점에서의 tangent space 자체는 vector space라는 사실이 “왜 매주 등장할 키 포인트인가”를 안다.
- pushforward (differential)의 그림: 한 manifold 위의 tangent vector를 다른 manifold 위로 옮긴다.

## 2. Why this matters

지난 주 우리는 “configuration space는 manifold다”라는 사실을 만졌다. 그게 사실은 이 스터디의 모든 챕터에 깔리는 가장 큰 변화다. 왜?

- pose가 manifold 위의 점이라면, “미분”이 단순한 \(\partial/\partial x\) 이상이다.
- 두 chart가 있을 때, 한 chart에서 본 derivative와 다른 chart에서 본 derivative가 어떻게 연결되는지를 알아야 한다.
- end-effector velocity, joint velocity, pose error, Jacobian — 이 모든 것이 “tangent space 위의 vector”다.
- tangent space는 항상 vector space다. 그래서 우리는 “휘어진 공간 위에서도 선형대수를 쓸 수 있다”. 이게 Lie group 사용의 핵심 트릭.

수학과가 아닌 사람한테 manifold 정의를 깊이 가르치는 건 비효율적이다. 그래서 이 주차는 **“로봇 계산이 왜 chart / tangent / pushforward라는 단어로 정리되는지”**의 사례별 사용 설명서 정도로 본다. Lee의 깊은 디테일은 의도적으로 잘라낸다.

## 3. 읽을 범위

- **Modern Robotics**: Ch.2 마지막 부분 (\(SO(3)\) topology 이야기), Ch.3.2.1 “rotation matrix는 9D 안의 3D manifold다” 한 문단.
- **Barfoot**: §7.1 도입부 (Lie group이 manifold라는 한 문단).
- **Lee**: Ch.1 §“Topological Manifolds”, Ch.1 §“Smooth Manifolds”, Ch.3 §“Tangent Vectors”. **필요한 만큼만**, 정의문 위주로. proof는 건너뛴다.

## 4. 핵심 정의

### 정의 1. Topological Manifold (n-차원)

- **직관**: 각 점 주위가 \(\mathbb{R}^n\)의 열린 조각처럼 생긴 공간.
- **정확한 정의 (약식)**: 위상공간 \(M\)이 (i) Hausdorff하고 (ii) 가산 기저(second-countable)를 갖고 (iii) 각 점이 \(\mathbb{R}^n\)의 열린 집합과 위상적으로 같은 어떤 열린 근방을 가질 때, \(M\)을 n-차원 topological manifold라고 한다.
- **로봇에서의 의미**: \(SO(3), SE(3), T^n\) 모두 이 조건을 만족한다. 즉 “로봇 코드에서 등장하는 모든 자세 공간은 manifold다”라는 말의 의미.

### 정의 2. Chart

- **직관**: manifold의 한 조각 위에 “좌표”를 입힌 것.
- **정확한 정의**: \(M\)의 열린집합 \(U \subset M\)과, \(U\)에서 \(\mathbb{R}^n\)의 열린집합으로의 위상동형사상 \(\varphi: U \to \varphi(U)\)의 쌍 \((U, \varphi)\).
- **로봇에서의 의미**: 회전을 표현하는 “axis-angle”, “Euler”, “quaternion” 같은 좌표화는 전부 SO(3)의 chart다. 어느 하나만으로 SO(3) 전체를 덮을 수는 없다 (gimbal lock = chart의 경계).

### 정의 3. Smooth Atlas / Smooth Structure

- **직관**: chart들의 모음 + 그것들이 서로 매끄럽게 이어진다는 보증.
- **약식 정의**: \(M\) 전체를 덮는 chart들의 모음 \(\{(U_\alpha, \varphi_\alpha)\}\) 중에서, 겹치는 영역의 transition map \(\varphi_\beta \circ \varphi_\alpha^{-1}\)이 모두 \(C^\infty\)이면, 그 모음을 smooth atlas라고 한다.
- **로봇에서의 의미**: 같은 회전을 quaternion으로도 axis-angle로도 적을 때, 두 표현 사이 변환이 매끄럽다는 사실. 그래서 chart 사이를 자유롭게 오갈 수 있다.

### 정의 4. Smooth Manifold

- **약식 정의**: topological manifold + smooth structure.
- **로봇에서의 의미**: 단순히 “모양”뿐 아니라 “미분 가능”이라는 구조까지 들어가 있다. \(SO(3), SE(3)\)는 모두 smooth manifold이고, 그래서 “velocity”와 “derivative”라는 단어를 쓸 수 있다.

### 정의 5. Tangent Vector at \(p \in M\) (via curves)

- **직관**: \(p\)를 지나는 곡선의 “순간 속도”.
- **약식 정의 1 (curve 정의)**: \(p \in M\)을 지나는 smooth curve \(\gamma: (-\epsilon, \epsilon) \to M, \gamma(0) = p\)들을 “초기 속도가 같다”라는 동치관계로 묶은 동치류. 이 동치류 하나를 “\(p\)에서의 tangent vector”라고 부른다.
- **로봇에서의 의미**: \(R(t)\)가 \(SO(3)\) 위의 곡선이고 \(R(0) = R\)이라면, \(\frac{dR}{dt}(0)\)이 \(SO(3)\)의 \(R\)에서의 tangent vector. 우리가 일상에서 부르는 “angular velocity”의 기하적 본체.

### 정의 6. Tangent Space \(T_pM\)

- **직관**: \(p\)에서 만들 수 있는 모든 tangent vector의 집합.
- **사실 (증명 생략)**: \(T_pM\)은 \(\dim(M)\)차원 vector space.
- **로봇에서의 의미**: pose는 group 위의 점이지만, **그 점에서의 “순간 운동들”은 항상 vector space**다. 이것이 “휘어진 공간 위에서 선형대수를 쓰는 트릭”의 정체.

### 정의 7. Smooth Map과 Differential (pushforward)

- **직관**: 두 manifold 사이의 매끄러운 함수 \(F: M \to N\)와, 그 함수의 “미분”.
- **정의**: 각 점 \(p\)에서, \(F\)는 \(T_pM \to T_{F(p)}N\)의 선형 사상 \(dF_p\)을 유도한다. 이걸 differential 또는 pushforward라고 부른다.
- **로봇에서의 의미**: forward kinematics \(F: \mathcal{C} \to SE(3), q \mapsto T(q)\)의 differential이 바로 Jacobian이다. 자세한 건 Week 9.

## 5. 핵심 공식

### 공식 1. Local coordinate change

같은 점 \(p\)에 대해 두 chart \(\varphi_1, \varphi_2\)에서 본 좌표를 \(x_1, x_2\)라 하자.

\[
x_2 = (\varphi_2 \circ \varphi_1^{-1})(x_1).
\]

이 transition map이 매끄럽다는 것이 smooth manifold의 핵심.

### 공식 2. Tangent vector의 좌표 변환

chart \(\varphi\)에서 좌표 \((x^1, \ldots, x^n)\)을 갖는다면, \(T_pM\)의 임의의 vector는

\[
v = v^i \frac{\partial}{\partial x^i}\bigg|_p
\]

(아인슈타인 합 컨벤션). 다른 chart에서의 좌표 \(\tilde x\)에서는

\[
\tilde v^j = \frac{\partial \tilde x^j}{\partial x^i} v^i.
\]

이게 좌표 의존적 “벡터의 변환”. 사실 우리는 로보틱스에서는 이 추상적 표현보다 “rotation matrix 표현으로 모든 걸 적는다”라는 우회를 택한다 — 그게 가능하다는 사실이 Lie group의 큰 선물.

### 공식 3. Differential의 좌표 표현

\(F: M \to N\), 두 manifold가 각각 chart에서 \(x, y\) 좌표를 가질 때:

\[
dF_p(v) = \left( \frac{\partial y^j}{\partial x^i}(p) v^i \right) \frac{\partial}{\partial y^j}\bigg|_{F(p)}.
\]

즉 differential은 좌표로 적으면 그냥 Jacobian matrix. 그래서 “Jacobian = differential의 좌표 표현”이라는 말이 성립한다 (Week 9).

### 공식 4. Tangent vector via curve

\(\gamma: (-\epsilon, \epsilon) \to M, \gamma(0) = p\)에 대해, 임의의 smooth 함수 \(f: M \to \mathbb{R}\)에 대해

\[
v(f) := \frac{d}{dt}\bigg|_{t=0} f(\gamma(t)).
\]

이 \(v\)가 \(T_pM\)의 원소. “velocity vector가 function에 대해 미분 operator로 작동한다”라는 관점이 derivation 정의의 출발점. 우리는 일상적으로 “\(v = \dot\gamma(0)\)”라고만 쓰면 된다.

### 공식 5. Rank-Nullity (행렬판은 익숙하지만 manifold 판은 새로움)

\(dF_p: T_pM \to T_{F(p)}N\)의 rank가 떨어지는 점을 singular point라고 부른다. 행렬판 rank-nullity는

\[
\dim T_pM = \dim \ker dF_p + \mathrm{rank}(dF_p).
\]

로봇에서는 Jacobian의 rank가 떨어지는 configuration이 곧 singular configuration. Week 9의 주제.

## 6. 손계산 예제

### 예제 1. \(S^1\)의 두 chart

\(S^1 = \{(\cos\theta, \sin\theta) : \theta \in \mathbb{R}\}\)을 생각하자.

- chart 1: \(\varphi_1: \{(\cos\theta, \sin\theta) : \theta \in (-\pi, \pi)\} \to (-\pi, \pi), (\cos\theta, \sin\theta) \mapsto \theta\).
- chart 2: \(\varphi_2: \{(\cos\theta, \sin\theta) : \theta \in (0, 2\pi)\} \to (0, 2\pi)\).

두 chart의 겹치는 영역은 \(\theta \in (0, \pi)\)와 \((-\pi, 0)\)에 해당하는 두 호. 그 위에서 transition map은 \(\varphi_2 \circ \varphi_1^{-1}\)이 (i) identity 또는 (ii) \(\theta \mapsto \theta + 2\pi\)로, 둘 다 매끄럽다.

\(S^1\)을 chart 하나로 덮을 수 없다는 것이 직관적으로 보인다: \(\theta = \pm\pi\)를 동시에 매끄럽게 포함하려면 두 chart 필요. **회전의 “gimbal lock”은 이 “하나의 chart로 안 덮인다”의 3D 회전 판본.**

### 예제 2. \(SO(3)\)에 axis-angle chart 시도

각 \(R \in SO(3)\)을 (axis \(\hat\omega \in S^2\), angle \(\theta \in [0, \pi]\))의 \(\hat\omega \theta \in \mathbb{R}^3\)로 표현. 이 표현은 \(\theta = 0\) 근처에서 잘 동작하지만 \(\theta = \pi\) 근처에서 \(\hat\omega\)와 \(-\hat\omega\)가 같은 회전을 줘서 동일점 문제가 발생. 즉 SO(3) 전체에 대해 하나의 매끄러운 chart로는 안 된다.

이게 “rotation은 vector가 아니다”의 형식적인 증거. SO(3)은 single chart로 cover되지 않는 manifold.

### 예제 3. \(T_p S^2\)의 시각화

\(S^2 \subset \mathbb{R}^3\)을 “구”라고 보고, 북극 \(p = (0,0,1)\)에서의 tangent space를 생각해 보자. 구 위에서 북극을 지나는 곡선 \(\gamma(t) = (\sin t \cos\alpha, \sin t \sin\alpha, \cos t)\)의 \(t = 0\) 미분은 \((\cos\alpha, \sin\alpha, 0)\). 따라서 \(T_p S^2\)는 \(\mathbb{R}^3\) 안의 평면 \(\{(x, y, 0)\}\). 2차원 vector space, 예상대로.

핵심 관찰: ambient space (\(\mathbb{R}^3\))의 일부 vector만 “tangent”이다. 나머지는 “sphere를 떠나는” 방향.

### 예제 4. \(T_I SO(3)\) 추측

\(SO(3)\)는 \(\mathbb{R}^{3\times 3}\) 안의 3차원 manifold. identity \(I\)에서의 tangent space는 어떤 3차원 부분공간일까?

\(R(t) \in SO(3)\)와 \(R(0) = I\)인 곡선을 잡고, \(R(t)R(t)^T = I\)를 \(t\)로 미분:

\[
\dot R(t)R(t)^T + R(t)\dot R(t)^T = 0.
\]

\(t = 0\)에 평가하면 \(\dot R(0) + \dot R(0)^T = 0\). 즉 \(\dot R(0)\)은 skew-symmetric. **\(T_I SO(3)\)는 \(3\times 3\) skew-symmetric 행렬의 공간 \(\mathfrak{so}(3)\)이다.** 3차원 vector space, 차원도 맞다.

이게 Week 3에서 본격적으로 다룰 결과의 “미리보기”.

### 예제 5. Differential 좌표 계산

\(F: \mathbb{R}^2 \to \mathbb{R}^2\), \(F(x, y) = (x + y^2, xy)\)에 대해 \(dF_{(1,1)}\)는?

\[
dF = \begin{bmatrix} \partial F_1/\partial x & \partial F_1/\partial y \\ \partial F_2/\partial x & \partial F_2/\partial y \end{bmatrix} = \begin{bmatrix} 1 & 2y \\ y & x \end{bmatrix}, \quad dF_{(1,1)} = \begin{bmatrix} 1 & 2 \\ 1 & 1 \end{bmatrix}.
\]

\(\det = -1 \neq 0\), 그러므로 \((1,1)\)은 regular point. 행렬은 익숙한 “Jacobian matrix”와 정확히 같다. **이것이 Week 9에서 “forward kinematics의 Jacobian = pushforward의 좌표 표현”이라는 말의 의미.**

## 7. 구조적 해석

### (a) 좌표 표현 ≠ 기하적 대상

회전 \(R \in SO(3)\)는 “표현 독립적인 무언가”다. quaternion으로 적든 axis-angle로 적든 rotation matrix로 적든, **같은 회전**을 가리킨다. 표현은 chart에 불과하다. 다른 chart에서는 다른 숫자로 적힐 뿐.

### (b) Tangent vector는 항상 vector space의 원소

회전 자체는 vector가 아니지만, “지금 회전이 어떻게 변하는지의 순간 변화율”은 vector space의 원소다. **이게 우리가 매주 쓰는 트릭의 핵심.** error / velocity / perturbation을 정의할 때는 항상 “group의 어떤 점에서의 tangent space로 옮긴 다음 vector처럼 다룬다”.

### (c) 같은 “tangent space”라도 점이 다르면 다른 공간

\(T_p M\)과 \(T_q M\)은 별개 공간이다. 둘을 연결하려면 별도 사상이 필요하다 (parallel transport, 또는 Lie group에서는 left/right translation). \(SO(3)\)에서는 left translation이 \(T_I SO(3) = \mathfrak{so}(3)\)을 임의의 \(T_R SO(3)\)으로 옮기는 자연스러운 방법을 준다.

### (d) Singularity = differential의 rank drop

“로봇의 singular configuration에서 Jacobian rank가 떨어진다”는 사실은, **사상의 differential의 rank가 떨어지는 점**이라는 만유의 미분기하 개념의 특수 사례. 자코비안 singularity는 manifold 사상의 일반 현상.

## 8. 로보틱스 응용

이번 주는 추상적이지만, 본격적인 활용은 다음과 같이 나뉘어 들어간다.

- **Forward kinematics**: \(F: \mathcal{C} \to SE(3), q \mapsto T(q)\)는 smooth map. \(dF_q\)가 Jacobian (Week 9).
- **Inverse kinematics**: \(F^{-1}\)이 잘 정의되는가? \(dF_q\)의 rank가 떨어지는 점이 singular configuration. 그 근처에서 IK는 ill-conditioned.
- **Manipulator velocity control**: end-effector velocity는 \(T_{T(q)} SE(3)\)의 원소. body / space에서 본 표현이 Week 3, 6에서 나옴.
- **Pose estimation**: 두 pose의 “error”를 어떻게 정의할 것인가? tangent space의 원소로 옮긴다 (Week 4의 log map). 이게 manifold 위 minimization의 핵심.
- **Motion primitive 학습**: dynamical movement primitive (DMP)를 SE(3)로 일반화할 때, “task에서 본 곡선의 tangent vector”가 SE(3)의 tangent space에 산다.

## 9. 수학적 위치: 로봇 개념과 수학 개념의 매핑

| 로봇에서 본 개념 | 수학에서의 이름 | 왜 중요한가 |
|---|---|---|
| Euler / quaternion / axis-angle / rotation matrix | SO(3) 위의 chart들 | 어느 표현이든 “같은 \(R\)”을 가리킴 |
| gimbal lock | chart의 경계 / 단일 chart로 cover 불가 | rotation은 single chart로 못 덮는다는 결과 |
| joint velocity, end-effector velocity | tangent vector | velocity는 vector space의 원소 |
| Jacobian \(J(\theta)\) | differential \(dF\)의 좌표 표현 | rank drop = singularity |
| forward kinematics map | smooth map between manifolds | 미분의 일반론이 그대로 적용 |
| 좌표 변환 (URDF의 frame change) | chart 변환 / transition map | 표현 사이의 매끄러운 변환 |

## 10. 미분기하 / 리만기하 연결

이번 주 내용은 미분기하의 기초 (smooth manifold, chart, tangent space, differential)이다. 다음 주차에서 그 위에 다음을 쌓는다.

- **Lie group**: smooth manifold + 부드러운 group operation. \(SO(3), SE(3)\)이 대표.
- **Lie algebra**: identity element에서의 tangent space \(T_e G\), \([\cdot, \cdot]\) bracket 구조를 갖춤. \(\mathfrak{so}(3), \mathfrak{se}(3)\).
- **Exponential map**: \(\mathfrak{g} \to G\)의 자연스러운 사상. 직선 (tangent space) → 곡선 (group) 사상.
- **Adjoint representation**: group element의 “tangent space를 자기 자신으로 옮기는” 자연스러운 작용.
- **Riemannian metric** (Week 11): tangent space에 내적을 입힌 구조. mass matrix의 기하적 해석.
- **Vector field, Lie bracket** (Week 7 sidebar): tangent vector를 manifold 전체에 부드럽게 깔아놓은 것, 그것들의 “비가환성 측정”.

이번 주 내용은 “기초 어휘”다. 실제 사용 사례는 Week 3부터.

## 11. 로봇러닝 연구 연결

추상적이지만, 이번 주가 정확히 안 되어 있으면 다음에서 헤맨다.

- **Continuous rotation representation (Zhou 2019, “On the Continuity of Rotation Representations in Neural Networks”)**: euler/quaternion이 “discontinuity”를 갖는다는 주장은 사실 “이 표현이 chart의 경계에 다다른다”라는 manifold 이야기. neural net이 학습하기 어려운 이유가 chart의 경계.
- **Diffusion on manifolds**: ImageGen 류 diffusion을 SE(3) 위로 가져올 때, “score / vector field가 tangent space에 산다”는 정의가 필요하다. 그래서 SE(3) diffusion 논문들이 \(\mathfrak{se}(3)\)에서 noise를 더한다.
- **Riemannian flow matching / Lie group flow matching**: 학습 대상 분포가 manifold 위에 있을 때, flow를 vector field로 정의하는 것이 자연스럽다 — 이번 주의 “vector field”가 그 출발점.
- **Equivariant networks**: \(SO(3), SE(3)\) equivariance를 강제하는 네트워크 설계는, smooth manifold 위의 group action을 정확히 모델링하는 것.

## 12. 연습문제와 상세 풀이

### 문제 1. \(S^1\)의 atlas

\(S^1\)을 두 개의 chart \((U_1, \varphi_1), (U_2, \varphi_2)\)로 덮어라. transition map이 매끄러움을 보여라.

**풀이.**
\(U_1 = S^1 \setminus \{(-1, 0)\}\), \(U_2 = S^1 \setminus \{(1, 0)\}\). 각각 stereographic projection을 chart로 두자.

\(\varphi_1(\cos\theta, \sin\theta) = \frac{\sin\theta}{1 + \cos\theta} = \tan(\theta/2)\) for \(\theta \in (-\pi, \pi)\).

\(\varphi_2(\cos\theta, \sin\theta) = \frac{\sin\theta}{1 - \cos\theta} = \cot(\theta/2)\) for \(\theta \in (0, 2\pi)\).

겹치는 영역 \(S^1 \setminus \{(-1,0), (1,0)\}\)에서 transition map은 \(t \mapsto 1/t\). \(t = 0\) 빼고 매끄러우며, 0은 한쪽 chart의 \(\theta = 0\), 다른 쪽 chart의 \(\theta = \pi\)에 해당해 두 chart의 도메인이 0을 포함하지 않으므로 문제 없다.

### 문제 2. Tangent space at identity of \(SO(2)\)

\(SO(2)\)의 identity에서의 tangent space를 직접 계산하여 vector space의 차원을 답하라.

**풀이.**
\(R(t) = \begin{bmatrix} \cos\theta(t) & -\sin\theta(t) \\ \sin\theta(t) & \cos\theta(t) \end{bmatrix}\), \(\theta(0) = 0\).

\(\dot R(0) = \begin{bmatrix} 0 & -\dot\theta(0) \\ \dot\theta(0) & 0 \end{bmatrix}\). 즉 모든 tangent는 \(\dot\theta\)배의 \(\begin{bmatrix} 0 & -1 \\ 1 & 0 \end{bmatrix}\). 1차원 vector space. \(\dim SO(2) = 1\)과 일치.

### 문제 3. Differential의 행렬 표현

\(F: \mathbb{R}^3 \to \mathbb{R}^2\), \(F(x, y, z) = (x^2 + y, yz)\)에 대해 \(dF_{(1, 1, 1)}\)를 행렬로 적어라. 이 점에서 \(F\)는 regular한가?

**풀이.**
\(dF = \begin{bmatrix} 2x & 1 & 0 \\ 0 & z & y \end{bmatrix}\). \((1,1,1)\)에서 \(\begin{bmatrix} 2 & 1 & 0 \\ 0 & 1 & 1 \end{bmatrix}\). 첫 두 컬럼이 선형 독립 → rank 2 = output 차원. 따라서 submersion (full row rank). regular.

### 문제 4. Pre-image of singular point

\(F: \mathbb{R}^2 \to \mathbb{R}\), \(F(x, y) = x^2 + y^2\). \(F^{-1}(1) = S^1\)이 manifold임을 differential 관점에서 설명하라. \(F^{-1}(0)\)은?

**풀이.**
\(dF = (2x, 2y)\). \((x, y) \neq (0, 0)\)일 때 rank 1 = output 차원 → regular value. regular value의 preimage는 manifold (정리). 1을 regular value로 갖는 \(F\)의 preimage = \(S^1\)는 manifold.

\(F^{-1}(0) = \{(0, 0)\}\), \(dF = (0, 0)\)이므로 0은 critical value. preimage는 단일점 (이건 manifold긴 하지만 0차원). 일반적으로 critical value의 preimage는 manifold 보장이 안 된다.

### 문제 5. SO(3)이 manifold인 이유 한 줄 증명 스케치

\(F: \mathbb{R}^{3\times 3} \to \mathrm{Sym}(3), R \mapsto R^TR\) (symmetric matrix로의 사상)에 대해, \(F^{-1}(I)\)에서 \(\det R = 1\)인 connected component가 \(SO(3)\)임을 본다. \(F\)의 differential을 \(I\)에서 계산하고 surjective임을 보여라.

**풀이 스케치.**
\(R(t) = I + tH\)에 대해 \(F(R(t)) = (I + tH)^T(I + tH) = I + t(H + H^T) + O(t^2)\). 따라서 \(dF_I(H) = H + H^T\).

이 사상의 image: 모든 symmetric matrix. (임의 \(S \in \mathrm{Sym}\)에 대해 \(H = S/2\) 잡으면 \(H + H^T = S\).) 따라서 surjective.

따라서 \(I\)는 regular value. \(F^{-1}(I)\)은 \(\dim(R^{3\times 3}) - \dim(\mathrm{Sym}) = 9 - 6 = 3\)차원 manifold. \(SO(3)\)의 차원과 일치.

이게 “SO(3)는 \(\mathbb{R}^9\) 안의 3차원 embedded manifold”의 표준 증명. proof를 다 외울 필요 없고, **“regular value의 preimage가 manifold”라는 그림 한 장**만 기억하면 된다.

## 13. 다음 주와의 연결

이번 주는 “manifold 위의 tangent space는 vector space다”까지였다. 다음 주(Week 3)는 **SO(3)에 이 그림을 구체적으로 적용**한다.

- \(R(t) \in SO(3)\)을 \(t\)로 미분하면 무엇이 나오는가?
- 그 결과 \(\dot R\)을 \(R\)로 “나누면” 무엇이 남는가? — body / space angular velocity의 정체.
- \(\mathfrak{so}(3) = T_I SO(3)\) = 3×3 skew-symmetric 행렬의 공간.
- skew-symmetric 행렬 \(\hat\omega\)와 vector \(\omega \in \mathbb{R}^3\) 사이의 hat / vee.

손으로 미리 풀어둘 것: \(R(t)R(t)^T = I\)를 미분해서 \(\dot R R^T\)가 skew-symmetric임을 자기 손으로 한 번 적어보기. Week 3 도입 첫 분량은 이걸 “자세히” 다룬다.
