# Week 6: se(3), Twist, Screw Motion

## 1. 학습 목표

- \(\mathfrak{se}(3)\)의 정의와 6차원 vector 표현 (twist) \(\mathcal{V} = (\omega, v) \in \mathbb{R}^6\)을 안다.
- hat / vee for \(\mathfrak{se}(3)\)를 자유롭게 쓴다. \([\mathcal{V}] = \begin{bmatrix} [\omega] & v \\ 0 & 0 \end{bmatrix}\).
- Body / Space twist의 정의와 차이를 안다.
- Chasles 정리 (모든 강체 운동은 screw)와 screw axis, pitch의 개념을 안다.
- SE(3) exp / log의 closed form (V matrix 등장)을 손계산할 수 있다.

## 2. Why this matters

지난 주 우리는 “pose는 SE(3)의 원소이고, 합성은 group 곱”이라는 사실을 손에 익혔다. 이제 다음 질문:

1. \(T(t) \in SE(3)\)가 시간에 따라 움직이면, 그 “순간 속도”는 무엇인가?
2. 그 순간 속도를 6개 숫자로 적으면 어떤 식이 되는가?
3. 두 pose 사이 “작은 변화”를 6-vector로 어떻게 적는가?
4. end-effector를 “이 방향으로 이 만큼” 움직이라는 명령을 어떻게 자연스럽게 줄까?

이 모두의 답이 **twist**다. twist는

- 6개 숫자 \((\omega, v) \in \mathbb{R}^6\)
- “회전 부분 + 병진 부분”
- 하지만 그냥 \((\dot R, \dot p)\)이 아닌 — group 구조와 호환되는 표현

이번 주가 끝나면, end-effector velocity, IMU integration, IK Jacobian, manipulator dynamics, SLAM error 모두 같은 6-vector 언어로 적을 수 있다.

## 3. 읽을 범위

- **Modern Robotics**: Ch.3.3.2 “Twists”, Ch.3.3.3 “Exponential Coordinates of Rigid-Body Motion”. screw axis 도입까지.
- **Barfoot**: §7.1.5, §7.1.6 (앞부분).
- **Lee**: Ch.20 Lie group / Lie algebra. 필요할 때만.

## 4. 핵심 정의

### 정의 1. Lie algebra \(\mathfrak{se}(3)\)

- **직관**: SE(3)의 identity tangent space.
- **정의**:
\[
\mathfrak{se}(3) = T_I SE(3) = \left\{ \begin{bmatrix} [\omega] & v \\ 0 & 0 \end{bmatrix} : \omega, v \in \mathbb{R}^3 \right\} \subset \mathbb{R}^{4\times 4}.
\]
- **로봇에서의 의미**: 강체의 instant velocity. 6차원 vector space.

### 정의 2. Twist (6-vector)

- **직관**: 강체의 instant motion을 6개 숫자로 적은 것.
- **정의**: \(\mathcal{V} = \begin{bmatrix} \omega \\ v \end{bmatrix} \in \mathbb{R}^6\). hat:
\[
[\mathcal{V}] = \begin{bmatrix} [\omega] & v \\ 0 & 0 \end{bmatrix}, \quad ([\mathcal{V}])^\vee = \mathcal{V}.
\]
- **로봇에서의 의미**: end-effector velocity, body velocity. 6개 컴포넌트 — 회전 3 + 병진 3.

**컨벤션**: 이 노트는 MR convention을 따른다. twist = \((\omega, v)\) 순서. 일부 책 / 코드 베이스는 \((v, \omega)\) 순서를 쓴다 — 그러면 adjoint 행렬 form이 달라진다. 본 노트에서는 일관되게 \((\omega, v)\).

### 정의 3. Body / Space twist

\(T(t) \in SE(3)\)의 곡선에 대해:

- **Space twist**: \([\mathcal{V}_s] = \dot T T^{-1}\). “world frame에서 본 강체의 velocity”.
- **Body twist**: \([\mathcal{V}_b] = T^{-1}\dot T\). “body frame에서 본 강체의 velocity”.

\([\mathcal{V}_b]\)와 \([\mathcal{V}_s]\)는 둘 다 \(\mathfrak{se}(3)\)의 원소이며 같은 운동의 다른 frame 표현.

### 정의 4. Screw axis

- **직관**: 강체 운동을 “하나의 축을 따라 동시에 회전 + 병진”으로 표현했을 때의 그 축.
- **정의 (단위 screw)**: \(\mathcal{S} = (\hat\omega, v) \in \mathbb{R}^6\) where \(\hat\omega \in S^2\) (단위 축) or \(\hat\omega = 0\) (순수 병진의 경우).
- **로봇에서의 의미**: PoE formula에서 각 joint를 “하나의 screw axis와 그 위의 운동량 \(\theta\)”로 표현 (Week 8).

### 정의 5. Chasles 정리

> **모든 강체 운동은 (단일한) screw motion으로 표현할 수 있다.**

즉 임의의 \(T \in SE(3)\)에 대해 어떤 axis \(\mathcal{S}\)와 양 \(\theta\)가 있어서 \(T = \exp([\mathcal{S}]\theta)\). \(SO(3)\)의 axis-angle의 SE(3) 일반화.

## 5. 핵심 공식

### 공식 1. Twist hat

\[
[\mathcal{V}] = \begin{bmatrix} [\omega] & v \\ 0 & 0 \end{bmatrix} \in \mathfrak{se}(3).
\]

마지막 행이 \((0, 0, 0, 0)\)이 되어 \(\mathfrak{se}(3)\)에 머무름.

### 공식 2. \(\dot T = [\mathcal{V}_s] T = T[\mathcal{V}_b]\)

같은 운동의 두 표현. \(\mathcal{V}_s = \mathrm{Ad}_T \mathcal{V}_b\) (Week 7 adjoint).

### 공식 3. SE(3) exponential — Rodrigues SE(3)판

\([\mathcal{V}] = \begin{bmatrix} [\omega] & v \\ 0 & 0 \end{bmatrix}\)에 대해

- \(\omega = 0\)인 경우 (순수 병진): \(\exp([\mathcal{V}]) = \begin{bmatrix} I & v \\ 0 & 1 \end{bmatrix}\).
- \(\omega \neq 0\)인 경우: \(\theta = \|\omega\|\), \(\hat\omega = \omega/\theta\),
\[
\exp([\mathcal{V}]) = \begin{bmatrix} \exp([\omega]) & G(\theta)v \\ 0 & 1 \end{bmatrix},
\]
where \(G(\theta) = I + \frac{1 - \cos\theta}{\theta}[\hat\omega] + \frac{\theta - \sin\theta}{\theta}[\hat\omega]^2 \cdot \frac{1}{\theta} = \frac{1}{\theta}\left(I\theta + (1 - \cos\theta)[\hat\omega] + (\theta - \sin\theta)[\hat\omega]^2\right)\cdot\frac{1}{?}\).

깔끔하게 적으면 (MR 식):
\[
G(\theta) = I\theta + (1 - \cos\theta)[\hat\omega] + (\theta - \sin\theta)[\hat\omega]^2,
\]
when twist is parameterized with \(\theta\) factored out (즉 \(\mathcal{V} = \mathcal{S}\theta\)). 그리고 translation 부분은 \(G(\theta)\, v\)에서 \(v\)가 단위 screw의 translation 컴포넌트.

이 식은 MR Ch.3.3.3에서 정확한 형식으로 등장한다. 본 노트는 형태만 기억하고, 수치 계산은 식대로 정확히 한다.

### 공식 4. SE(3) logarithm

역으로 \(T \in SE(3)\)이 주어지면:
- 회전부분 \(R\)에서 \(\theta\)와 \(\hat\omega\)를 (SO(3) log로) 뽑음.
- 그리고 \(v = G^{-1}(\theta) p\)에서 \(v\) 추출.

\(G^{-1}\)의 폐형식이 존재 (MR Ch.3.3.3).

### 공식 5. Body velocity와 space velocity의 변환

\[
\mathcal{V}_s = \mathrm{Ad}_T \mathcal{V}_b, \quad \mathcal{V}_b = \mathrm{Ad}_{T^{-1}} \mathcal{V}_s,
\]
where
\[
\mathrm{Ad}_T = \begin{bmatrix} R & 0 \\ [p]R & R \end{bmatrix}.
\]

자세히는 Week 7.

### 공식 6. Pose error in tangent space

두 pose \(T_1, T_2\)에 대해

\[
\xi = \log(T_1^{-1}T_2)^\vee \in \mathbb{R}^6.
\]

\(\|\xi\|\)는 두 pose 사이 “자연스러운” 거리 — 회전과 병진의 6차원 거리. 단, weight 없으면 단위 차이로 의미 손상 가능 (Week 11, 12).

## 6. 손계산 예제

### 예제 1. 순수 병진의 twist

\(T(t) = \begin{bmatrix} I & tv \\ 0 & 1 \end{bmatrix}\) (시간에 따라 \(tv\)만큼 일정 속도로 이동). \(\dot T = \begin{bmatrix} 0 & v \\ 0 & 0 \end{bmatrix}\). \(\dot T T^{-1} = \begin{bmatrix} 0 & v \\ 0 & 0 \end{bmatrix}\). vee 취하면 \(\mathcal{V}_s = (0, v)\). \(\omega = 0\), 병진만 있는 twist. 일관.

### 예제 2. 순수 회전의 twist

\(T(t) = \begin{bmatrix} R(t) & 0 \\ 0 & 1 \end{bmatrix}\) where \(R(t) = R_z(t)\). \(\dot T = \begin{bmatrix} \dot R & 0 \\ 0 & 0 \end{bmatrix}\). \(T^{-1} = \begin{bmatrix} R^T & 0 \\ 0 & 1 \end{bmatrix}\). \(\dot T T^{-1} = \begin{bmatrix} \dot R R^T & 0 \\ 0 & 0 \end{bmatrix} = \begin{bmatrix} [0,0,1] & 0 \\ 0 & 0 \end{bmatrix}\). \(\mathcal{V}_s = (0, 0, 1, 0, 0, 0)\). 즉 \(\omega = (0,0,1), v = 0\). 예상.

### 예제 3. Screw motion: 회전축 + 동일 축 병진

z축으로 회전하면서 z축 방향으로도 이동. \(T(t) = \begin{bmatrix} R_z(t) & (0, 0, t \cdot h) \\ 0 & 1 \end{bmatrix}\) (pitch \(h\): 라디안당 z 이동량).

\(\dot T = \begin{bmatrix} \dot R_z & (0,0,h) \\ 0 & 0 \end{bmatrix}\), \(T^{-1} = \begin{bmatrix} R_z^T & -R_z^T(0,0,th) \\ 0 & 1 \end{bmatrix} = \begin{bmatrix} R_z^T & (0,0,-th) \\ 0 & 1 \end{bmatrix}\) (\(R_z\)는 z 성분 그대로).

\(\dot T T^{-1}\)의 위쪽 \(3\times 3\): \(\dot R_z R_z^T = [(0,0,1)]\). 위쪽 column 4: \(\dot R_z \cdot (0,0,-th) + (0,0,h) = (0,0,0) + (0,0,h) = (0,0,h)\) (\(\dot R_z\)의 마지막 행/열이 0). 따라서 \(\mathcal{V}_s = ((0,0,1), (0,0,h)) = (0,0,1,0,0,h)\). 회전축 z, 그 축에 평행한 병진 \(h\) → 정확히 screw motion. pitch = h.

### 예제 4. Body vs space twist

위 screw 예제에서 \(T^{-1}\dot T\)를 계산: \(R_z^T \dot R_z = [(0,0,1)]\). column 4: \(R_z^T \cdot (0,0,h) = (0,0,h)\) (z 성분 invariant). 즉 \(\mathcal{V}_b = (0,0,1,0,0,h)\), \(\mathcal{V}_s\)와 같음. 이유: 회전축이 z, body frame과 space frame이 z축에 대해 일치 → twist 같음. 일반 case에서는 다름.

### 예제 5. Pose error as twist

\(T_1 = I\), \(T_2 = \begin{bmatrix} R_z(\pi/6) & (1, 0, 0) \\ 0 & 1 \end{bmatrix}\).

\(T_1^{-1}T_2 = T_2\). log \(T_2\): 회전 부분 → \(\omega = (0, 0, \pi/6)\). \(v = G^{-1}(\pi/6) \cdot (1, 0, 0)\). \(G(\pi/6)\)을 \(\hat\omega = (0,0,1)\)에서 계산하면 \(G(\theta) = I\theta + (1-\cos\theta)[\hat\omega] + (\theta - \sin\theta)[\hat\omega]^2\). \(\theta = \pi/6\), \(\sin = 1/2\), \(\cos = \sqrt 3/2\).

\([\hat\omega] = \begin{bmatrix} 0 & -1 & 0 \\ 1 & 0 & 0 \\ 0 & 0 & 0 \end{bmatrix}\), \([\hat\omega]^2 = \mathrm{diag}(-1, -1, 0)\).

\(G(\pi/6) = \pi/6 \cdot I + (1 - \sqrt 3/2)[\hat\omega] + (\pi/6 - 1/2)[\hat\omega]^2\). xy 부분에서

\(G\) restricted to xy block: \(\begin{bmatrix} \pi/6 - (\pi/6 - 1/2) & -(1 - \sqrt 3/2) \\ (1 - \sqrt 3/2) & \pi/6 - (\pi/6 - 1/2) \end{bmatrix} = \begin{bmatrix} 1/2 & -(1 - \sqrt 3/2) \\ 1 - \sqrt 3/2 & 1/2 \end{bmatrix}\).

수치: \(1 - \sqrt 3/2 \approx 0.134\). \(G_{xy} \approx \begin{bmatrix} 0.5 & -0.134 \\ 0.134 & 0.5 \end{bmatrix}\). z 성분은 \(\pi/6\).

\(G^{-1}_{xy}\)을 계산해서 \(v_{xy} = G_{xy}^{-1}(1, 0)\)를 구한다. \(\det G_{xy} = 0.25 + 0.018 \approx 0.268\). \(G_{xy}^{-1} \approx \frac{1}{0.268}\begin{bmatrix} 0.5 & 0.134 \\ -0.134 & 0.5 \end{bmatrix}\). 곱하면 \((0.5/0.268, -0.134/0.268) \approx (1.87, -0.5)\).

따라서 \(v \approx (1.87, -0.5, 0)\), \(\omega = (0, 0, \pi/6)\). 6-vector twist \(\xi \approx (0, 0, 0.524, 1.87, -0.5, 0)\).

해석: “이 axis로 \(\pi/6\) 라디안 회전하면서 동시에 \(v\)만큼 병진”하면 \(T_2\)에 도달. 직관적으로 “(1, 0, 0)에 그냥 가는 게 아니라, 회전이 동시에 일어나서 곡선 경로를 따라가는 합성”이라 \(v_x > 1\), \(v_y \neq 0\). screw motion의 본질.

## 7. 구조적 해석

### (a) twist는 6-vector but “단순 (회전, 병진)” 아님

twist의 “병진 부분” \(v\)는 “현재 위치의 시간 미분”이 아니다. screw motion의 helical 구조 때문에 \(v\)가 단순한 \(\dot p\)가 아니다. 정확히는:

\(\dot p = [\omega_s] p + v_s\) (space frame),

즉 “\(p\)가 회전 효과에 따라도 움직이고, 추가로 \(v_s\)만큼 병진”.

### (b) Lie algebra \(\mathfrak{se}(3)\)는 6차원 vector space

\(\mathbb{R}^6\)과 자연스럽게 동형. 그래서 우리는 twist를 “6-vector”로 적는다. 그러나 Lie bracket이 자명하지 않다 (\([\mathcal{V}_1, \mathcal{V}_2] \neq 0\)). 이게 SE(3)이 비가환 group이라는 사실의 algebra 표현. 자세히는 Week 7.

### (c) Body / Space는 같은 운동의 frame 좌표 선택

회전과 같은 패턴. 단, SE(3)에서는 \([p]R\) 항이 끼어들어서 변환이 단순 회전 곱이 아님 (adjoint, Week 7).

### (d) Screw motion의 보편성 (Chasles)

“모든 \(T \in SE(3)\)는 어떤 screw exp으로 표현된다”는 사실은 강체 운동의 강력한 정리. 평행이동 + 회전을 분리해서 다루기보다는 “하나의 screw axis”로 통합 표현. PoE의 자연스러움이 여기서 옴.

### (e) Pure translation은 “screw with infinite pitch” (관습)

\(\omega = 0\)일 때는 screw axis가 안 정해지지만, 형식적으로 “pitch가 무한대인 screw”로 본다. 또는 단순히 별도 case로 처리. 코드에서는 \(\|\omega\|\)가 작으면 분기.

## 8. 로보틱스 응용

### Manipulator velocity command

end-effector twist \(\mathcal{V}_b\) (body) 또는 \(\mathcal{V}_s\) (space) 명령. PD / impedance controller에서 자주 사용. \(\dot T = T \mathcal{V}_b^\wedge\) 적분으로 desired pose 시퀀스 생성.

### Joint velocity → end-effector twist

\(\mathcal{V} = J(\theta)\dot\theta\). Jacobian이 joint velocity (n-vector)를 twist (6-vector)로 옮긴다 (Week 9).

### IMU + camera VIO

camera frame의 motion이 SE(3) 위의 trajectory. 두 frame 사이의 relative motion을 twist로 표현하고 적분 / 추정.

### Imitation learning chunk

end-effector trajectory \(T_t\)의 시퀀스 → \(\xi_t = \log(T_t^{-1}T_{t+1})^\vee\)을 학습 데이터로 → 6-vector 시퀀스를 transformer로 모델링.

### MPC / iLQR on SE(3)

state \(T \in SE(3)\), action = twist. dynamics \(\dot T = T [\mathcal{V}_b]\)를 manifold 위에서 풀고, optimization은 tangent space의 perturbation으로 (Week 10).

## 9. 수학적 위치: 로봇 개념과 수학 개념의 매핑

| 로봇에서 본 개념 | 수학에서의 이름 | 왜 중요한가 |
|---|---|---|
| twist \(\mathcal{V} = (\omega, v)\) | element of Lie algebra \(\mathfrak{se}(3)\) | velocity가 vector space에 산다 |
| body / space twist | left / right trivialization of tangent bundle | 같은 운동의 좌표 선택 |
| screw axis + pitch | one-parameter subgroup of SE(3) | 모든 강체 운동의 캐노니컬 표현 |
| pose error 6-vector | log on SE(3) | manifold error의 vector form |
| velocity integration \(T \leftarrow T\exp(\mathcal{V}_b dt)\) | flow along left-invariant vector field | 적분이 SE(3)에 머무름 |
| FK Jacobian column = screw | tangent map의 좌표 | Week 9 |

## 10. 미분기하 / 리만기하 연결

\(\mathfrak{se}(3)\)는 6차원 Lie algebra. 그 구조:

- vector space \(\cong \mathbb{R}^6\).
- Lie bracket \([\mathcal{V}_1, \mathcal{V}_2] = \mathrm{ad}_{\mathcal{V}_1}\mathcal{V}_2\) where \(\mathrm{ad}_{\mathcal{V}}\)는 행렬. Week 7에서 다룸.
- exp map \(\mathfrak{se}(3) \to SE(3)\), surjective. log map은 부분적 inverse.

**Chasles 정리의 수학적 의미**: \(SE(3)\)의 모든 원소가 “one-parameter subgroup의 어떤 시간에서의 값”이라는 것 = exp이 onto. 이건 \(SE(3)\)의 connectivity와 그 구조 (\(SO(3)\)이 compact + connected, \(\mathbb{R}^3\)이 connected)의 직접 결과.

### Riemannian metric의 부재 (다시)

\(SE(3)\)는 자연스러운 bi-invariant Riemannian metric이 없다. left- 또는 right-invariant metric만 있고, weight (회전 vs 병진의 단위 매칭)를 task-specific하게 정해야 함.

### Vector field와 flow의 관계

\(\dot T = T[\mathcal{V}_b]\)는 SE(3) 위의 “right-invariant vector field”의 flow를 쓴 식. \(\mathcal{V}_b\)가 변하지 않으면 flow는 1-parameter subgroup \(t \mapsto T_0 \exp(t[\mathcal{V}_b])\).

이게 Week 11의 mechanical system의 운동방정식과 Week 12의 motion model의 출발점.

## 11. 로봇러닝 연구 연결

- **VLA action head 설계**: end-effector pose delta를 출력할 때 “6D twist + exp”의 형태가 표준. transformer가 6-vector를 출력하면 manifold 위로 자연스럽게 올라감.
- **Diffusion policy on SE(3)**: trajectory \(T_t\) → tangent representation \(\xi_t = \log(T_t^{-1}T_{t+1})^\vee\)으로 변환 후 diffusion. 결과를 다시 exp로 SE(3)에 매핑.
- **DMP on SE(3)**: dynamical movement primitive를 SE(3) trajectory로 확장. canonical form의 “forcing term”이 \(\mathfrak{se}(3)\)의 vector.
- **Equivariant policy**: input의 SE(3) group action에 대해 output twist가 \(\mathrm{Ad}\)로 변환되는 architecture (e.g. PointNet equivariant variant).
- **RL exploration on SE(3)**: Gaussian noise를 \(\mathbb{R}^6\) twist에 추가 후 exp으로 update. Cartesian action에 추가하는 것보다 자연스러움.

## 12. 연습문제와 상세 풀이

### 문제 1. 마지막 행 0 유지

\(\dot T T^{-1}\)의 마지막 행이 항상 \((0, 0, 0, 0)\)임을 보여라.

**풀이.**
\(T = \begin{bmatrix} R & p \\ 0 & 1 \end{bmatrix}\), \(\dot T = \begin{bmatrix} \dot R & \dot p \\ 0 & 0 \end{bmatrix}\). \(T^{-1}\)의 위는 \(R^T, -R^Tp\), 아래는 \(0, 1\). 곱셈 마지막 행: \(\dot T\)의 마지막 행 \((0, 0, 0, 0)\) × anything = \((0, 0, 0, 0)\). ✓

### 문제 2. \(\dot T = T [\mathcal{V}_b]\)에서 \([\mathcal{V}_b] \in \mathfrak{se}(3)\) 확인

위 식의 좌변 \(\dot T\)의 마지막 행이 0 → \(T \cdot [\mathcal{V}_b]\)의 마지막 행도 0 → \([\mathcal{V}_b]\)의 마지막 행이 0 ((0,0,0,0) — \(\mathfrak{se}(3)\)의 조건). 그리고 \([\omega_b]\)가 skew. 결론: \([\mathcal{V}_b] \in \mathfrak{se}(3)\). ✓

(증명을 좀 더 자세히 적으면 \(R^T \dot R = [\omega_b]\) skew, \(R^T(\dot p - \dot R R^T p) = R^T\dot p - [\omega_b] R^T p = v_b\) 정의.)

### 문제 3. Pure rotation twist → exp = SO(3) rotation only

\(\mathcal{V} = (\omega, 0)\), \(\omega \neq 0\). \(\exp([\mathcal{V}]) = \begin{bmatrix} \exp([\omega]) & 0 \\ 0 & 1 \end{bmatrix}\)임을 SE(3) exp 공식에서 확인.

**풀이.**
\(G(\theta) v = G(\theta) \cdot 0 = 0\). 따라서 translation 부분 0. 회전 부분 \(\exp([\omega])\)는 Rodrigues 그대로. 일치.

### 문제 4. Pure translation의 screw axis

twist \(\mathcal{V} = (0, v)\)의 “screw axis”와 “pitch”를 적어라.

**풀이.**
\(\omega = 0\)이므로 “회전이 없음”. screw axis가 잘 정의 안 됨 (infinite pitch). 대신 “순수 병진” case로 별도 처리. 단위 방향 \(\hat v = v/\|v\|\)이 “움직이는 방향”, 그 한 step \(\theta = \|v\|\). PoE에서 prismatic joint는 이 형태.

### 문제 5. SE(3) exp의 group homomorphism 성질

\(\exp([\mathcal{V}_1])\exp([\mathcal{V}_2]) \stackrel{?}{=} \exp([\mathcal{V}_1 + \mathcal{V}_2])\)? 일반적으로 거짓임을 보여라.

**풀이.**
\(\mathcal{V}_1 = ((0,0,\theta_1), 0)\), \(\mathcal{V}_2 = (0, (a, 0, 0))\). 첫 번째는 z회전, 두 번째는 x병진.

\(\exp([\mathcal{V}_1]) = \begin{bmatrix} R_z(\theta_1) & 0 \\ 0 & 1 \end{bmatrix}\), \(\exp([\mathcal{V}_2]) = \begin{bmatrix} I & (a, 0, 0) \\ 0 & 1 \end{bmatrix}\).

곱: \(\begin{bmatrix} R_z(\theta_1) & R_z(\theta_1)(a,0,0) \\ 0 & 1 \end{bmatrix} = \begin{bmatrix} R_z(\theta_1) & (a\cos\theta_1, a\sin\theta_1, 0) \\ 0 & 1 \end{bmatrix}\).

vs \(\exp([\mathcal{V}_1 + \mathcal{V}_2])\): 위 SE(3) exp 공식에서 \(\omega = (0,0,\theta_1)\), \(v = (a, 0, 0)\). \(G(\theta_1)v\)는 \((a, 0, 0)\)이 아니라 \(G_{xy}(\theta_1)(a, 0)\) 같은 형태. 이게 곱의 \((a\cos\theta_1, a\sin\theta_1, 0)\)와 다름. 따라서 \(\exp(\mathcal{V}_1)\exp(\mathcal{V}_2) \neq \exp(\mathcal{V}_1 + \mathcal{V}_2)\). 비가환 group의 특성. BCH (Week 7)가 정확한 차이 측정.

## 13. 다음 주와의 연결

이번 주: \(\mathfrak{se}(3)\), twist, body/space, screw motion. 다음 주(Week 7)는 **frame 변환의 자세한 사상**을 다룬다.

- **Adjoint** \(\mathrm{Ad}_T\): twist의 frame 변환. \(\mathcal{V}_s = \mathrm{Ad}_T \mathcal{V}_b\).
- **BCH formula**: \(\exp X \exp Y = \exp(X + Y + \frac{1}{2}[X, Y] + \cdots)\). small perturbation의 1차/2차 분석.
- **Left / Right perturbation**: \(T \leftarrow T \exp(\xi^\wedge)\) vs \(T \leftarrow \exp(\xi^\wedge) T\). 어느 쪽 frame에서의 작은 변화인지.
- **Lie bracket** (sidebar): \([\mathcal{V}_1, \mathcal{V}_2]\)의 정체.

미리 풀어둘 것: \(\mathrm{Ad}_T = \begin{bmatrix} R & 0 \\ [p]R & R \end{bmatrix}\)임을 \(\mathcal{V}_s = T\mathcal{V}_b^\wedge T^{-1}\)에서 직접 계산. (\(4\times 4\) 행렬 곱셈을 \(6\times 6\) action으로 옮기는 작업.)
