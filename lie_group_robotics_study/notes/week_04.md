# Week 4: so(3), Hat/Vee, Exponential and Log Map

## 1. 학습 목표

- \(\mathfrak{so}(3)\)이 vector space로서 \(\mathbb{R}^3\)과 동형임을 hat / vee로 자유롭게 표현한다.
- Matrix exponential \(\exp([\hat\omega]\theta)\)이 “단위 axis-angle을 회전 행렬로 끌어올린다”는 사실을 안다.
- Rodrigues formula \(R = I + \sin\theta[\hat\omega] + (1 - \cos\theta)[\hat\omega]^2\)을 직접 유도할 수 있다.
- Log map \(R \mapsto [\hat\omega]\theta\)을 손계산할 수 있다. trace identity와 angle wrap-around도 다룬다.
- 두 회전 사이의 error를 \(\log(R_1^T R_2)^\vee\)로 정의하는 것의 의미와 효과를 안다.

## 2. Why this matters

지난 주: rotation matrix는 9개 숫자이지만 자유도 3. tangent space는 \(\mathfrak{so}(3)\), \(\mathbb{R}^3\)과 동형. 좋다. 그런데 두 가지가 빠져 있다.

1. **vector \(\omega \in \mathbb{R}^3\)으로 표현된 “회전”을 실제 rotation matrix로 어떻게 바꾸는가?**
2. **반대로 rotation matrix가 주어졌을 때, 그것이 “어느 축 어느 각도”인지 어떻게 얻는가?**

이 두 사상이 exp map (수학) = Rodrigues formula (로보틱스) = matrix exponential of skew (계산)과 그 역, log map이다.

이번 주를 끝내고 나면:

- IMU의 angular velocity로 attitude를 적분할 때 “dt 만큼 어떻게 \(R\)을 update해야 하는지” 직접 코드를 짤 수 있다.
- “이 회전과 저 회전이 얼마나 다른가?”의 의미를 정량화하고, MSE loss와 다른 자연스러운 손실 함수를 쓸 수 있다.
- attitude estimation, pose estimation, pose graph optimization의 가장 작은 building block을 손에 넣는다.

## 3. 읽을 범위

- **Modern Robotics**: Ch.3.2.3 “Exponential Coordinates of Rotation”. 특히 Rodrigues formula 유도.
- **Barfoot**: §7.1.3 (SO(3) exp / log), §7.1.4 (Jacobian of SO(3)).
- **Lee**: Ch.20 “Matrix Lie Groups”의 exp 정의 부분, 필요할 때만.

## 4. 핵심 정의

### 정의 1. Exponential of a matrix

- **직관**: 스칼라 \(e^x = \sum_k x^k/k!\)의 행렬 일반화.
- **정의**: \(A \in \mathbb{R}^{n\times n}\)에 대해
\[
\exp(A) = \sum_{k=0}^\infty \frac{A^k}{k!}.
\]
이 급수는 항상 수렴 (Lee Ch.20).
- **로봇에서의 의미**: \([\hat\omega]\theta \in \mathfrak{so}(3)\)을 \(SO(3)\)의 원소로 “올린다”.

### 정의 2. Exponential coordinates of rotation

- **직관**: 회전을 “axis \(\hat\omega\)와 angle \(\theta\)의 곱”으로 적은 것.
- **정의**: \(R = \exp([\hat\omega]\theta)\). 여기서 \(\hat\omega \in S^2\) (unit axis), \(\theta \in \mathbb{R}\) (angle, sign 포함).
- **로봇에서의 의미**: axis-angle 표현. \(\omega = \hat\omega \theta \in \mathbb{R}^3\)을 “3-vector exponential coordinate”로 부른다.

### 정의 3. Rodrigues formula

\[
R = \exp([\hat\omega]\theta) = I + \sin\theta\,[\hat\omega] + (1 - \cos\theta)\,[\hat\omega]^2.
\]

- **로봇에서의 의미**: matrix exp의 무한 급수를 (단위 axis라는 가정 덕분에) 유한 3항 식으로 만든다.

### 정의 4. Log map of SO(3)

- **직관**: rotation matrix에서 axis-angle을 뽑는다.
- **정의 (대표 식)**: \(R \in SO(3)\)에 대해 \(\theta = \arccos\!\big((\mathrm{tr}(R) - 1)/2\big)\)와 axis는
\[
[\hat\omega] = \frac{1}{2\sin\theta}(R - R^T), \quad \text{when } \sin\theta \neq 0.
\]
- **로봇에서의 의미**: rotation의 “크기”와 “축”을 동시에 뽑는다. error를 vector로 표현하는 첫 단추.

### 정의 5. Right-invariant 형식의 흐름

\(R(t) = \exp([\hat\omega]t)\)는 \(\dot R = [\hat\omega] R\)을 푼다. 즉 “일정한 space angular velocity \(\omega\)로 회전”하는 곡선.

같은 식 \(R(t) = R_0 \exp([\hat\omega]t)\)는 \(\dot R = R [\hat\omega]\)이고 “일정한 body angular velocity”의 곡선.

## 5. 핵심 공식

### 공식 1. Skew 제곱과 세제곱

\(\hat\omega\)가 단위 벡터일 때:

\[
[\hat\omega]^2 = \hat\omega\hat\omega^T - I, \quad [\hat\omega]^3 = -[\hat\omega].
\]

증명 (세제곱): \([\hat\omega]^2 \hat\omega = (\hat\omega \hat\omega^T - I)\hat\omega = \hat\omega \cdot 1 - \hat\omega = 0\). 그래서 \([\hat\omega]^3 = [\hat\omega] \cdot [\hat\omega]^2\)에서 \(\hat\omega\)는 nullspace에 있고, 나머지 2D 평면에서는 90도 회전 \([\hat\omega]\). 그 평면에서 \([\hat\omega]^2 = -I\) (해당 평면 한정), 따라서 \([\hat\omega]^3 v = [\hat\omega] \cdot (-v) = -[\hat\omega]v\) — 평면 위의 \(v\)에 대해. 결국 모든 \(v\)에 대해 \([\hat\omega]^3 v = -[\hat\omega] v\).

### 공식 2. Rodrigues formula 유도

\[
\exp([\hat\omega]\theta) = \sum_{k \geq 0} \frac{([\hat\omega]\theta)^k}{k!}.
\]

\([\hat\omega]^3 = -[\hat\omega]\)을 사용해서 \([\hat\omega]^k\)를 \(I, [\hat\omega], [\hat\omega]^2\) 셋 중 하나로 reduce:
- \([\hat\omega]^{2k+1} = (-1)^k [\hat\omega]\),
- \([\hat\omega]^{2k} = (-1)^{k-1}[\hat\omega]^2\) for \(k \geq 1\).

따라서

\[
\exp([\hat\omega]\theta) = I + [\hat\omega]\sum_{k\geq 0}\frac{(-1)^k \theta^{2k+1}}{(2k+1)!} + [\hat\omega]^2\sum_{k\geq 1}\frac{(-1)^{k-1}\theta^{2k}}{(2k)!}.
\]

첫 sum = \(\sin\theta\). 두 번째 sum: \(\sum_{k\geq 1}\frac{(-1)^{k-1}\theta^{2k}}{(2k)!} = 1 - \cos\theta\).

따라서

\[
\boxed{R = I + \sin\theta\,[\hat\omega] + (1 - \cos\theta)\,[\hat\omega]^2.}
\]

### 공식 3. 단위가 아닌 \(\omega\)에서

일반적으로 \(\omega \in \mathbb{R}^3\)에 대해 \(\theta = \|\omega\|\), \(\hat\omega = \omega / \theta\). 그러면

\[
\exp([\omega]) = I + \frac{\sin\theta}{\theta}[\omega] + \frac{1 - \cos\theta}{\theta^2}[\omega]^2.
\]

이게 “직접 \(\omega = \hat\omega\theta\)로 적힌 vector에서 \(R\)을 뽑는 식”.

### 공식 4. Log map (대표적 분기)

\(R \in SO(3)\):
- \(R = I\): \(\theta = 0\), axis 미정 (관습으로 \(\hat\omega = (0,0,1)\)).
- \(\theta \in (0, \pi)\): \(\theta = \arccos\!\big((\mathrm{tr}(R)-1)/2\big), [\hat\omega] = \frac{1}{2\sin\theta}(R - R^T)\).
- \(\theta = \pi\) (즉 \(\mathrm{tr}(R) = -1\)): \(R - R^T = 0\)이므로 위 공식 안 됨. \(R + I = 2\hat\omega\hat\omega^T\) 등으로 axis 추출.

### 공식 5. Error in tangent space

두 회전 \(R_1, R_2\)에 대해

\[
e := \log(R_1^T R_2)^\vee \in \mathbb{R}^3.
\]

이 벡터 \(e\)가 “\(R_1\)에서 \(R_2\)로 가려면 어떻게 회전해야 하는가”의 axis-angle 벡터. \(\|e\|\)가 두 회전 사이 각도. norm 자체가 자연스러운 distance.

### 공식 6. Attitude integration

\(\omega(t)\)가 알려져 있을 때

\[
R(t + dt) \approx R(t) \exp([\omega_b(t)]\, dt).
\]

dt가 작으면 1차 근사 \(R(t+dt) \approx R(t) (I + [\omega_b]\,dt)\)도 OK. 하지만 step이 커지면 \(R^TR = I\)가 깨진다. exp 형식이 안전.

## 6. 손계산 예제

### 예제 1. z축 회전의 exp

\(\omega = (0, 0, 1)\), \(\theta\) 라디안. \([\omega] = \begin{bmatrix} 0 & -1 & 0 \\ 1 & 0 & 0 \\ 0 & 0 & 0 \end{bmatrix}\). \([\omega]^2 = \begin{bmatrix} -1 & 0 & 0 \\ 0 & -1 & 0 \\ 0 & 0 & 0 \end{bmatrix}\).

Rodrigues:
\(R = I + \sin\theta[\omega] + (1 - \cos\theta)[\omega]^2\)
\(= \begin{bmatrix} 1 - (1-\cos\theta) & -\sin\theta & 0 \\ \sin\theta & 1 - (1-\cos\theta) & 0 \\ 0 & 0 & 1 \end{bmatrix} = \begin{bmatrix} \cos\theta & -\sin\theta & 0 \\ \sin\theta & \cos\theta & 0 \\ 0 & 0 & 1 \end{bmatrix}\).

기대한 z축 회전 행렬.

### 예제 2. log map의 수치 예제

\(R = \begin{bmatrix} 0 & -1 & 0 \\ 1 & 0 & 0 \\ 0 & 0 & 1 \end{bmatrix}\) (z축 90도).

\(\mathrm{tr}(R) = 0 + 0 + 1 = 1\). \(\theta = \arccos(0) = \pi/2\). \([\hat\omega] = \frac{1}{2\sin(\pi/2)}(R - R^T) = \frac{1}{2} \begin{bmatrix} 0 & -2 & 0 \\ 2 & 0 & 0 \\ 0 & 0 & 0 \end{bmatrix} = \begin{bmatrix} 0 & -1 & 0 \\ 1 & 0 & 0 \\ 0 & 0 & 0 \end{bmatrix}\). vee를 취하면 \(\hat\omega = (0, 0, 1)\). 결과: 축 \((0,0,1)\), 각 \(\pi/2\). 정확.

### 예제 3. 두 회전의 error

\(R_1 = R_z(0)\) = I, \(R_2 = R_z(\pi/6)\). \(R_1^T R_2 = R_z(\pi/6)\). log = \((0, 0, \pi/6)\). norm \(\pi/6\). 두 회전이 \(\pi/6\) 라디안 떨어져 있다는 직관과 일치.

### 예제 4. 비축정렬 case

\(R = \exp([\omega])\), \(\omega = (1, 1, 0)\). \(\theta = \sqrt 2\), \(\hat\omega = (1, 1, 0)/\sqrt 2\).

\([\omega] = \begin{bmatrix} 0 & 0 & 1 \\ 0 & 0 & -1 \\ -1 & 1 & 0 \end{bmatrix}\) (위의 hat 정의에서 \(\omega = (\omega_1, \omega_2, \omega_3) = (1, 1, 0)\)).

Rodrigues: \(R = I + \frac{\sin\sqrt 2}{\sqrt 2}[\omega] + \frac{1 - \cos\sqrt 2}{2}[\omega]^2\). 손으로 \([\omega]^2\)을 계산 (independent practice). 결과를 \(R^TR\)에 대입해 \(I\) 나오는지 확인. (이 부분은 학생 손에 맡긴다.)

### 예제 5. Attitude integration 한 step

\(R_0 = I\), \(\omega_b = (0, 0, 1)\) (rad/s), \(dt = 0.1\). \(R_1 = R_0 \exp([\omega_b]\cdot dt) = \exp([\omega_b]\cdot 0.1) = R_z(0.1)\). 즉

\(R_1 = \begin{bmatrix} \cos 0.1 & -\sin 0.1 & 0 \\ \sin 0.1 & \cos 0.1 & 0 \\ 0 & 0 & 1 \end{bmatrix} \approx \begin{bmatrix} 0.995 & -0.0998 & 0 \\ 0.0998 & 0.995 & 0 \\ 0 & 0 & 1 \end{bmatrix}\). \(R_1^TR_1 = I\) 깨끗하게 만족 (직접 계산해보면 \(\cos^2 + \sin^2 = 1\) 덕분).

만약 1차 근사 \(R_1 = R_0 + R_0[\omega_b]\cdot dt = I + [\omega_b]\cdot 0.1\)을 써 보면 \((1,1)\) entry 1, \((2,2)\) entry 1 — 즉 unitary가 아님. 적분 step이 작으면 무시할 만하지만 누적되면 SO(3) 떠난다. exp이 옳다.

## 7. 구조적 해석

### (a) 직선 (tangent space) → 곡선 (group)

\([\hat\omega]\theta \in \mathfrak{so}(3)\)은 vector. 직선 위의 한 점 같은 것. exp가 이걸 \(SO(3)\) 위의 곡선의 한 점으로 옮긴다. **\(\mathfrak{so}(3)\)이 “평탄한 모형”, exp이 “구부려서 group에 갖다 붙이는” 사상.**

### (b) Identity 근방에서 exp은 isomorphism, 그러나 멀어지면 깨진다

- \(\theta < \pi\) 영역에서는 exp이 1:1. log을 항상 잘 정의 가능.
- \(\theta = \pi\)에서는 axis가 모호 (\(\hat\omega, -\hat\omega\)가 같은 회전). log이 “정렬되지 않은 두 답”을 가짐.
- \(\theta > \pi\)는 \(2\pi - \theta\)의 회전과 같음.

이게 SO(3)이 “compact, 단순연결 아님”의 결과.

### (c) Rodrigues는 “3항 식”

행렬 무한 급수가 유한 3항 식으로 줄어든다는 사실은 SO(3) 특유의 것 (skew의 minimal polynomial이 \([\omega]^3 = -\|\omega\|^2 [\omega]\) 형태이기 때문). 그래서 SO(3) 위 계산은 항상 빠르고 안정적.

### (d) Tangent space \(\mathfrak{so}(3) = \mathbb{R}^3\)와의 동치

vector \(\omega\)와 skew \([\omega]\)는 같은 정보. 표현이 다를 뿐. 그래서 IMU의 “3-vector angular velocity”와 “skew matrix \([\omega]\)”는 항상 hat / vee로 자유롭게 오갈 수 있다.

### (e) 좌측 / 우측 exp

\(R = R_0 \exp(X)\) (우측)과 \(R = \exp(X) R_0\) (좌측)은 다른 운동을 정의:
- 우측: body frame에서 \(X\)만큼 회전.
- 좌측: space frame에서 \(X\)만큼 회전.

이 구분은 Week 7에서 본격적으로 적분과 perturbation의 의미와 연결.

## 8. 로보틱스 응용

### Attitude estimation

drone, legged robot, AR 헤드셋의 자세 추정. complementary filter 또는 EKF의 “mean state”가 \(R \in SO(3)\). update step에서 small rotation을 더할 때는 \(R \leftarrow R \exp([\delta]\)) 같은 형태로 작성. 단순 \(R \leftarrow R + \delta R\)이면 SO(3)을 떠난다.

### Manipulator orientation control

end-effector 목표 \(R_d\), 현재 \(R\). orientation error \(e_R = \log(R^T R_d)^\vee\). 이 vector를 PD에 넣어 \(\omega_b\) 명령으로 변환. **MSE \(\|R - R_d\|^2\)는 쓰면 안 된다.** SO(3) 위 거리가 아니다.

### Visual odometry, ICP

두 점군의 정렬에서 rotation 보정량을 axis-angle로 update. \(R \leftarrow R \exp([\delta\omega])\) iteration. 작은 step일 때 안정적.

### Robot learning의 rotation output

policy가 “end-effector orientation delta”를 출력 → 출력을 \(\omega \in \mathbb{R}^3\)로 두고 \(R_{t+1} = R_t \exp([\omega])\)으로 update. 학습에서 \(\omega \in \mathbb{R}^3\)는 vector space에 잘 산다.

## 9. 수학적 위치: 로봇 개념과 수학 개념의 매핑

| 로봇에서 본 개념 | 수학에서의 이름 | 왜 중요한가 |
|---|---|---|
| axis-angle \(\hat\omega\theta\) | exponential coordinates on \(SO(3)\) | tangent space의 한 점 |
| Rodrigues formula | matrix exponential closed form | exp map의 폐형 표현 |
| log of rotation | logarithm map on \(SO(3)\) | group → tangent |
| attitude integration \(R \leftarrow R\exp(\omega dt)\) | exponential map along Lie algebra trajectory | 적분이 항상 \(SO(3)\)에 머무름 |
| orientation error vector \(\log(R_1^T R_2)^\vee\) | log of group commutator | manifold error의 vector 형 |
| \(\theta = \pi\) 특이성 | log map이 cut locus에서 multi-valued | 회전 표현 학습의 발산 원인 |

## 10. 미분기하 / 리만기하 연결

- **Exp map은 일반 Lie group에서도 정의**되며, 일반적으로 \(\mathfrak{g} \to G\). \(SO(3)\)에서는 matrix exponential과 일치.
- **Log map은 exp의 국소 역사상**. 항상 잘 정의되지는 않는다 (cut locus에서 multi-valued).
- **Rodrigues는 \(SO(3)\)의 “일등 시민” 사실**이다. \(SE(3)\)에도 비슷한 closed-form (Week 6).
- **Bi-invariant metric**: \(SO(3)\)는 자연스러운 bi-invariant Riemannian metric을 갖는다. 이 metric으로 잰 distance가 정확히 \(\|\log(R_1^T R_2)^\vee\|\)와 같다.

이번 주의 한 줄 요약 (수학적 위치):

> **\(\mathfrak{so}(3) \xrightarrow{\exp} SO(3)\)은 surjective smooth map이고, identity 근방에서 diffeomorphism. 그 역이 log map. error / velocity 계산의 거의 모든 곳에서 등장한다.**

## 11. 로봇러닝 연구 연결

- **Rotation loss in pose regression**: \(\|\log(R_{\text{pred}}^T R_{\text{gt}})^\vee\|^2\)를 직접 손실로 쓰는 경우 (e.g. PoseNet 후속). 또는 quaternion 거리 \(1 - |q_1 \cdot q_2|\)를 쓰는 경우와 비교 검토.
- **VLA pose chunking**: end-effector pose trajectory의 frame-to-frame delta를 \(\log(T_t^{-1}T_{t+1})^\vee\)로 정의하여 학습 → \(\mathfrak{se}(3)\) vector 시퀀스. (Week 6 도입.)
- **Diffusion on SO(3)**: noise를 \(\mathfrak{so}(3) = \mathbb{R}^3\)에서 sample → \(\exp\)으로 SO(3) 위에서 더하기. 다음 step의 “score function”도 tangent space에서.
- **Equivariance training**: rotation augmentation을 \(\exp([\omega])\)으로 sampling.
- **Hand pose estimation**: 모든 joint orientation을 axis-angle로 출력. \(\theta = \pi\) 근처에서의 instability가 보고되어 있음.

## 12. 연습문제와 상세 풀이

### 문제 1. \([\hat\omega]^3 = -[\hat\omega]\) 검증 (단위 axis)

\(\hat\omega = (1, 0, 0)\)에 대해 \([\hat\omega]^2, [\hat\omega]^3\)을 직접 계산하여 확인.

**풀이.**
\([\hat\omega] = \begin{bmatrix} 0 & 0 & 0 \\ 0 & 0 & -1 \\ 0 & 1 & 0 \end{bmatrix}\). \([\hat\omega]^2 = \begin{bmatrix} 0 & 0 & 0 \\ 0 & -1 & 0 \\ 0 & 0 & -1 \end{bmatrix}\). \([\hat\omega]^3 = [\hat\omega]^2 \cdot [\hat\omega] = \begin{bmatrix} 0 & 0 & 0 \\ 0 & 0 & 1 \\ 0 & -1 & 0 \end{bmatrix} = -[\hat\omega]\). 일치.

### 문제 2. Rodrigues로 x축 30도

\(\hat\omega = (1, 0, 0)\), \(\theta = \pi/6\). \(R\)을 계산.

**풀이.**
\(\sin\pi/6 = 1/2\), \(\cos\pi/6 = \sqrt 3/2\), \(1 - \cos\pi/6 = 1 - \sqrt 3/2\).

\(R = I + (1/2)[\hat\omega] + (1 - \sqrt 3/2)[\hat\omega]^2\)
\(= \begin{bmatrix} 1 & 0 & 0 \\ 0 & 1 & 0 \\ 0 & 0 & 1 \end{bmatrix} + \begin{bmatrix} 0 & 0 & 0 \\ 0 & 0 & -1/2 \\ 0 & 1/2 & 0 \end{bmatrix} + (1 - \sqrt 3/2)\begin{bmatrix} 0 & 0 & 0 \\ 0 & -1 & 0 \\ 0 & 0 & -1 \end{bmatrix}\).

\((2,2)\) entry: \(1 + 0 + (1 - \sqrt 3/2)(-1) = 1 - 1 + \sqrt 3/2 = \sqrt 3/2 = \cos\pi/6\). ✓
\((3,2)\) entry: \(0 + 1/2 + 0 = 1/2 = \sin\pi/6\). ✓
다른 entry도 \(R_x(\pi/6)\)과 일치.

### 문제 3. Log map at \(\mathrm{tr}(R) = -1\) (\(\theta = \pi\))

\(R = R_z(\pi)\), 즉 \(R = \begin{bmatrix} -1 & 0 & 0 \\ 0 & -1 & 0 \\ 0 & 0 & 1 \end{bmatrix}\). 표준 log 공식이 실패하는 이유와 우회 방법.

**풀이.**
\(\mathrm{tr}(R) = -1\), \(\theta = \arccos(-1) = \pi\). 표준 공식의 분모 \(\sin\theta = 0\)이므로 분모 0. 우회: \(R = -I + 2\hat\omega\hat\omega^T\)이므로 \(R + I = 2\hat\omega\hat\omega^T\). \(R + I = \begin{bmatrix} 0 & 0 & 0 \\ 0 & 0 & 0 \\ 0 & 0 & 2 \end{bmatrix}\), 그 column space는 \(\hat\omega = (0, 0, 1)\) 방향. 따라서 \(\hat\omega = (0,0,1)\), \(\theta = \pi\). 결과 vector \(\omega = (0, 0, \pi)\).

\(\hat\omega = (0,0,-1)\)도 같은 회전 → 두 답은 같은 회전. log이 이 점에서 “multi-valued”인 이유.

### 문제 4. exp의 그룹 동치

\(\omega_1 = (1, 0, 0)\), \(\omega_2 = (0, 1, 0)\). \(\exp([\omega_1])\exp([\omega_2])\)가 일반적으로 \(\exp([\omega_1] + [\omega_2])\)와 다르다는 것을 small angle approx로 보여라.

**풀이.**
\(\exp([\omega_1]) \approx I + [\omega_1] + [\omega_1]^2/2\). 비슷하게 \(\omega_2\). 곱은 \(I + [\omega_1] + [\omega_2] + [\omega_1][\omega_2] + (...)/2\). 더한 합은 \(\exp([\omega_1] + [\omega_2]) \approx I + [\omega_1] + [\omega_2] + ([\omega_1] + [\omega_2])^2/2 = I + [\omega_1] + [\omega_2] + ([\omega_1]^2 + [\omega_1][\omega_2] + [\omega_2][\omega_1] + [\omega_2]^2)/2\). 차이는 \([\omega_1][\omega_2] - ([\omega_1][\omega_2] + [\omega_2][\omega_1])/2 = ([\omega_1][\omega_2] - [\omega_2][\omega_1])/2 = [[\omega_1], [\omega_2]]/2\). 0이 아니다 (\(\omega_1, \omega_2\)가 commute 안 하므로). 이게 BCH formula 1차 보정. Week 7.

### 문제 5. \(R \exp([\omega]) R^T = \exp([R\omega])\)

이 항등식을 보여라.

**풀이.**
\(R \exp([\omega]) R^T = R(I + [\omega] + [\omega]^2/2 + \cdots)R^T = I + R[\omega]R^T + R[\omega]^2R^T/2 + \cdots\). \(R[\omega]R^T = [R\omega]\) (Week 3 문제 4). \(R[\omega]^2 R^T = R[\omega]R^T R[\omega]R^T = [R\omega]^2\). 따라서 전체 급수 = \(\exp([R\omega])\). 일치.

이 항등식의 의미: rotation을 conjugation하면 “axis만 회전된 같은 종류의 회전”이 나온다. Week 7 adjoint의 직접 예.

## 13. 다음 주와의 연결

이번 주: SO(3) 위 exp/log, Rodrigues, error vector. 다음 주(Week 5)는 **위치까지 포함한 SE(3)**으로 일반화.

- \(T = \begin{bmatrix} R & p \\ 0 & 1 \end{bmatrix}\)의 정의.
- pose composition \(T_1 T_2\)의 의미.
- pose의 역 \(T^{-1} = \begin{bmatrix} R^T & -R^T p \\ 0 & 1 \end{bmatrix}\).
- SE(3)도 matrix Lie group, 자유도 6.

미리 풀어둘 것: \(T = \begin{bmatrix} R & p \\ 0 & 1 \end{bmatrix}\)의 역을 직접 계산하고, \(T T^{-1} = I_4\) 확인. 다음 주 첫 5분 안에 다시 한다.
