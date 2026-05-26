# Week 7: Adjoint, BCH, Perturbation Propagation

## 1. 학습 목표

- Adjoint \(\mathrm{Ad}_T\)의 정의와 의미 — twist의 frame 변환 — 를 안다.
- Adjoint를 손계산할 수 있다. \(\mathcal{V}_s = \mathrm{Ad}_T\mathcal{V}_b\)을 직접 적용.
- Left perturbation과 right perturbation의 차이를 정확히 안다. 어느 쪽이 “world frame perturbation”이고 어느 쪽이 “body frame perturbation”인지.
- BCH formula의 1차 / 2차 의미를 알고, 작은 perturbation의 누적이 단순 더하기가 아닌 이유를 안다.
- (sidebar) Lie bracket이 노/노화를 측정한다는 것 — BCH의 \([X, Y]\) term이 그것 — 를 안다. Lie bracket을 “필수 학습 대상”으로는 두지 않는다.

## 2. Why this matters

이 주차는 **state estimation, covariance propagation, IK의 미세조정**의 토대다. 핵심 질문 셋:

1. **pose perturbation을 어느 frame에서 표현하는가?** 같은 “작은 회전”이라도 world에서 0.1 rad과 body에서 0.1 rad은 다른 운동이다.
2. **왜 작은 변화들을 단순히 더하면 안 되는가?** 두 회전을 차례로 적용한 결과는 두 회전을 “더한” 것과 정확히는 다르다. SE(3)이 비가환 group이라서.
3. **adjoint가 covariance propagation과 Jacobian 변환에 왜 등장하는가?** twist의 frame을 바꾸면 그 위에 정의된 모든 양 (Jacobian column, covariance matrix)도 같이 변환된다.

이 셋을 풀면 Week 12 (pose graph optimization) 전체가 자연스럽게 따라온다.

이 주차의 디자인 의도: **Lie bracket / vector field 자체에 시간을 너무 쓰지 말 것.** Lie bracket은 BCH의 1차 보정 항으로만 보이고 넘어간다. Lie bracket을 본격적으로 다뤄야 controllability를 깊게 다룰 수 있지만, 이 스터디는 거기까지 가지 않는다.

## 3. 읽을 범위

- **Modern Robotics**: Ch.3.3.2 끝부분 adjoint, Ch.3.3.3 끝부분 (참고).
- **Barfoot**: §7.1.6 (Adjoint), §7.2 (BCH, perturbation). **이 주차의 메인 텍스트**.
- **Lee**: Ch.8 “Vector Fields and Lie Bracket” — sidebar로만, 필요할 때.

## 4. 핵심 정의

### 정의 1. Adjoint \(\mathrm{Ad}_T\) of SE(3)

- **직관**: pose \(T\)가 주어졌을 때, “body frame에서 본 twist를 space frame에서 본 twist로 옮기는” 사상.
- **정의**: \(\mathrm{Ad}_T: \mathfrak{se}(3) \to \mathfrak{se}(3)\), \(X \mapsto TXT^{-1}\). 6×6 행렬 형태:
\[
\mathrm{Ad}_T = \begin{bmatrix} R & 0 \\ [p]R & R \end{bmatrix}, \quad \text{for } T = \begin{bmatrix} R & p \\ 0 & 1 \end{bmatrix}.
\]
- **로봇에서의 의미**: \(\mathcal{V}_s = \mathrm{Ad}_T\mathcal{V}_b\). frame 변환. covariance matrix도 같은 행렬로 변환됨.

(주의: twist를 \((v, \omega)\) 순서로 적는 책에서는 \(\mathrm{Ad}_T\)의 위/아래 블록 위치가 바뀜. 본 노트는 \((\omega, v)\) MR 컨벤션.)

### 정의 2. Adjoint of SO(3)

\[
\mathrm{Ad}_R = R \in SO(3).
\]

즉 SO(3)에서는 adjoint가 그냥 자기 자신. \(\omega_s = R\omega_b\).

### 정의 3. Left vs Right perturbation

\(T \in SE(3)\)의 “작은 변화”를 두 가지 방식으로 적을 수 있다:

- **Right perturbation**: \(T' = T \exp(\xi^\wedge)\). 의미: “body frame에서 \(\xi\)만큼 변화”.
- **Left perturbation**: \(T' = \exp(\xi^\wedge) T\). 의미: “world frame에서 \(\xi\)만큼 변화”.

같은 “작은 변화”라도 frame에 따라 \(\xi\)의 값이 다르다 (adjoint로 변환).

본 노트는 명시하지 않는 한 **right perturbation** 컨벤션.

### 정의 4. Baker–Campbell–Hausdorff (BCH) formula

\[
\log(\exp(X)\exp(Y)) = X + Y + \frac{1}{2}[X, Y] + \frac{1}{12}([X, [X, Y]] + [Y, [Y, X]]) + \cdots.
\]

(여기서 \([X, Y] = XY - YX\), matrix commutator. \(\mathfrak{so}(3), \mathfrak{se}(3)\)에서는 양변이 \(\mathfrak{g}\)의 원소.)

- **직관**: 두 운동을 합성한 결과를 “tangent space에서 더하기 + 보정”으로 표현.
- **로봇에서의 의미**: 작은 perturbation의 누적이 단순 합이 아닌 이유. 2차 이하 항만 종종 쓴다.

### 정의 5. Lie bracket (sidebar)

- **약식 정의**: matrix Lie algebra에서 \([X, Y] = XY - YX\).
- **수학적 정의**: vector field 사이의 commutator. 두 흐름을 짧게 번갈아 했을 때 차이를 측정.
- **이 주차에서의 사용**: BCH의 2차 보정 항. 비가환성의 양적 표현. 이 이상으로 깊이 안 들어간다.

### 정의 6. Adjoint Lie algebra \(\mathrm{ad}_X\)

\(\mathrm{ad}_X: \mathfrak{g} \to \mathfrak{g}\), \(Y \mapsto [X, Y]\). 6차원 \(\mathfrak{se}(3)\)에서는 \(6\times 6\) 행렬. BCH의 commutator 항을 행렬화한 것.

## 5. 핵심 공식

### 공식 1. Adjoint의 정의식

\[
\mathrm{Ad}_T(X) = TXT^{-1}, \quad X \in \mathfrak{se}(3).
\]

또는 6-vector form: \(\mathrm{Ad}_T\mathcal{V} \in \mathbb{R}^6\).

### 공식 2. SE(3) adjoint 행렬

\[
\mathrm{Ad}_T = \begin{bmatrix} R & 0 \\ [p]R & R \end{bmatrix}.
\]

여기서 \([p]R\)은 \(3\times 3\), translation \(p\)에서 만든 skew와 \(R\)의 곱.

### 공식 3. Body ↔ Space twist

\[
\mathcal{V}_s = \mathrm{Ad}_T \mathcal{V}_b, \quad \mathcal{V}_b = \mathrm{Ad}_{T^{-1}}\mathcal{V}_s.
\]

### 공식 4. Adjoint composition

\[
\mathrm{Ad}_{T_1 T_2} = \mathrm{Ad}_{T_1}\mathrm{Ad}_{T_2}, \quad \mathrm{Ad}_{T^{-1}} = (\mathrm{Ad}_T)^{-1}.
\]

이게 “adjoint가 group homomorphism”의 의미.

### 공식 5. Left ↔ Right perturbation 변환

\(T \exp(\xi_b^\wedge) = \exp(\xi_s^\wedge) T\) ⇔ \(\xi_s = \mathrm{Ad}_T \xi_b\). 같은 perturbation을 어느 쪽에 적느냐의 차이는 adjoint.

### 공식 6. BCH 1차 근사

\(X, Y\)가 작을 때:

\[
\log(\exp X \exp Y) \approx X + Y + \frac{1}{2}[X, Y].
\]

직관: 단순 더하기 \(X + Y\)에 “비가환성 보정” \(\frac{1}{2}[X, Y]\)을 추가.

### 공식 7. Covariance propagation under group action

\(T' = T \exp(\xi^\wedge)\), \(\xi \sim \mathcal{N}(0, \Sigma)\). 이걸 다른 frame에서 보면:

\[
T' = \exp((\mathrm{Ad}_T\xi)^\wedge) T,
\]

따라서 left perturbation의 covariance: \(\Sigma_{\text{left}} = \mathrm{Ad}_T \Sigma \mathrm{Ad}_T^T\).

이 식이 SLAM / SLAM-style filter에서 정말 자주 등장.

### 공식 8. Adjoint of Jacobian

space Jacobian \(J_s\)와 body Jacobian \(J_b\) (Week 9)는

\[
J_s = \mathrm{Ad}_T J_b.
\]

frame 변환의 직접 결과.

## 6. 손계산 예제

### 예제 1. Pure translation의 adjoint

\(T = \begin{bmatrix} I & p \\ 0 & 1 \end{bmatrix}\)일 때 \(\mathrm{Ad}_T = \begin{bmatrix} I & 0 \\ [p] & I \end{bmatrix}\). 임의 twist \(\mathcal{V}_b = (\omega_b, v_b)\)에 작용:

\(\mathrm{Ad}_T \mathcal{V}_b = \begin{bmatrix} \omega_b \\ [p]\omega_b + v_b \end{bmatrix} = (\omega_b, v_b + p \times \omega_b)\).

해석: body가 “회전하지만 회전축이 origin에서 \(p\)만큼 떨어진 점에 있다”라는 상황. body twist의 회전 부분은 그대로지만, 병진 부분이 “회전 축에서 \(p\)만큼 떨어진 곳에서 보는 효과”로 \(p \times \omega_b\) 추가. 강체역학의 \(v = v_0 + \omega \times r\) 공식의 본체.

### 예제 2. Pure rotation의 adjoint

\(T = \begin{bmatrix} R & 0 \\ 0 & 1 \end{bmatrix}\): \(\mathrm{Ad}_T = \begin{bmatrix} R & 0 \\ 0 & R \end{bmatrix}\). \(\mathcal{V}_b = (\omega_b, v_b) \to (R\omega_b, R v_b)\). 회전만 있는 frame 변환은 회전 부분, 병진 부분 각각 회전.

### 예제 3. 일반 case adjoint 계산

\(R = R_z(\pi/2), p = (1, 0, 0)\). \(\mathrm{Ad}_T\)는 \(6\times 6\):

상위 block: \(R = \begin{bmatrix} 0 & -1 & 0 \\ 1 & 0 & 0 \\ 0 & 0 & 1 \end{bmatrix}\).
하위-좌 block: \([p]R\). \([p] = \begin{bmatrix} 0 & 0 & 0 \\ 0 & 0 & -1 \\ 0 & 1 & 0 \end{bmatrix}\). \([p]R = \begin{bmatrix} 0 & 0 & 0 \\ 0 & 0 & -1 \\ 1 & 0 & 0 \end{bmatrix}\).
하위-우 block: \(R\) (위와 같음).

\(\mathrm{Ad}_T = \begin{bmatrix} 0 & -1 & 0 & 0 & 0 & 0 \\ 1 & 0 & 0 & 0 & 0 & 0 \\ 0 & 0 & 1 & 0 & 0 & 0 \\ 0 & 0 & 0 & 0 & -1 & 0 \\ 0 & 0 & -1 & 1 & 0 & 0 \\ 1 & 0 & 0 & 0 & 0 & 1 \end{bmatrix}\).

body twist \(\mathcal{V}_b = (0, 0, 1, 0, 0, 0)\) (body z축 회전):

\(\mathrm{Ad}_T\mathcal{V}_b = (0, 0, 1, 0, -1, 0)\).

해석: body z = world z (회전이 z축이라 그대로), 그러나 회전축이 \(p = (1, 0, 0)\)에 위치 → world 원점에서 보면 “z축 회전 + 원점이 회전중심을 따라 움직임 = world y 방향으로 추가 병진”. 정확히 \(p \times \omega = (1,0,0) \times (0,0,1) = (0,-1,0)\)이 빠짐. 일치.

### 예제 4. Left vs Right perturbation 변환

\(T\)에 right perturbation \(\xi_b = (0.1, 0, 0, 0, 0, 0)\) (body x축 0.1 rad 회전) 가했다고 하자. 이게 world 좌표에서는 \(\xi_s = \mathrm{Ad}_T \xi_b\)인 left perturbation과 동치.

\(T\) = 위 예제 3. \(\mathrm{Ad}_T \xi_b\)의 위쪽 3성분: \(R \cdot (0.1, 0, 0) = (0, 0.1, 0)\). 아래쪽 3성분: \([p]R(0.1, 0, 0) = [p](0, 0.1, 0) = (-0.1 \cdot 0, -0.1 \cdot 0, 0.1) = (0, 0, 0.1)\) (실제로 \([p](0,0.1,0) = -0.1 \cdot ([p]_2) = -0.1 \cdot (0,0,1) = (0,0,-0.1)\)? — 다시 계산.)

\([p] = \begin{bmatrix} 0 & 0 & 0 \\ 0 & 0 & -1 \\ 0 & 1 & 0 \end{bmatrix}\), \([p](0, 0.1, 0) = (0, 0, 0.1)\). 따라서 \(\xi_s = (0, 0.1, 0, 0, 0, 0.1)\). world frame에서 보면 “y축 회전 0.1 + z 방향 0.1 병진”에 해당.

해석: body x축 회전이 world에서 y축 회전 (R 때문), 그리고 회전중심이 \((1,0,0)\)에 있으므로 원점은 z 방향으로 따라 움직임. 같은 운동을 다른 frame에서 본 좌표 표현.

### 예제 5. BCH 1차 적용

\(X = [(0, 0, 0.1)]\) (z축 small rotation), \(Y = [(0.1, 0, 0)]\) (x축 small rotation), 둘 다 SO(3) algebra. \(\log(\exp X \exp Y) \approx X + Y + \frac{1}{2}[X, Y]\).

\([X, Y] = XY - YX\). \(X = 0.1 \cdot [\hat z]\), \(Y = 0.1 \cdot [\hat x]\). \([\hat z][\hat x] = [\hat z \times \hat x] = [\hat y]\) (실은 \([\hat z][\hat x]\)는 commutator를 통해 \([\hat z \times \hat x]\)와 직접 같진 않다 — 일반 공식 \([[\omega_1], [\omega_2]] = [\omega_1 \times \omega_2]\)을 적용).

\([X, Y] = 0.01 [\hat z \times \hat x] = 0.01 [\hat y]\). 따라서 BCH 보정 항: \(\frac{1}{2}[X, Y] = 0.005 [\hat y]\).

결과 axis-angle vector: \(\omega = (0.1, 0, 0) + (0, 0, 0.1) + (0, 0.005, 0) = (0.1, 0.005, 0.1)\). 즉 “z회전 + x회전”을 차례로 한 결과의 axis-angle은 단순 합 \((0.1, 0, 0.1)\)이 아니라 “middle ground에서 살짝 휘어진” \((0.1, 0.005, 0.1)\). 비가환성의 양적 표현.

(고차 항을 무시한 근사. 실제로는 더 큰 회전일수록 보정도 커짐.)

## 7. 구조적 해석

### (a) Adjoint = “same vector, different frame”

같은 twist를 두 frame (body, space)에서 본 좌표는 다르다. 그 변환이 \(\mathrm{Ad}_T\). 핵심: **twist 자체는 기하적 대상, frame은 우리가 선택한 시점**.

비유: 동일한 바람을 “지면 좌표계”와 “비행기 좌표계”에서 적으면 좌표는 다르지만 바람 자체는 하나. 두 좌표를 연결하는 변환 = Adjoint.

### (b) Left / Right 선택은 “어느 frame에서 noise를 정의하는가”

- 센서 noise는 보통 body frame에서 자연: IMU bias, 카메라 자세 noise.
- prior / map은 보통 world frame에서 자연: GPS uncertainty, landmark fix.

문제마다 “어느 쪽에서 perturbation의 의미가 자연스러운가”를 선택. 자세한 선택 가이드는 Barfoot §7.2.

### (c) BCH = 비가환 group의 “덧셈 보정 시리즈”

가환 group (R^n)이면 \(\exp(X)\exp(Y) = \exp(X + Y)\) (단순 더하기). 비가환이면 \(X + Y\)에 \([X, Y]/2\) 보정 + 더 작은 보정들. **이 보정이 0이 아닌 정도가 “group의 곡률”**. SO(3), SE(3)은 작지 않은 비가환성을 가짐.

### (d) Lie bracket의 정성적 의미 (sidebar)

\([X, Y]\)는 “X 방향으로 짧게 이동, Y 방향으로 짧게 이동, X 반대로 짧게, Y 반대로 짧게” 했을 때의 net displacement의 leading order. 즉 “두 방향이 commute하지 않는 정도”. 이게 nonholonomic 자동차의 평행주차 가능성과 직결 (sidebar).

> **자동차 sidebar**: 자동차의 입력은 “전진/후진”과 “회전”이다. 옆 방향은 입력으로 못 준다. 그러나 “전진, 회전, 후진, 회전 반대로”를 짧게 반복하면 옆으로 살짝 움직인다. 이게 정확히 \([X_{\text{전진}}, X_{\text{회전}}]\)이 옆 방향 vector이기 때문. controllability 관점: 시스템의 reachable set이 입력 vector field들과 그들의 모든 iterated bracket이 spans하는 distribution의 적분. Chow-Rashevsky 정리 — 이 스터디의 범위 밖.

### (e) Covariance가 group action으로 변환

\(\Sigma\)도 일반 행렬이지만, “tangent space의 행렬”이므로 frame이 바뀌면 \(\mathrm{Ad}_T \Sigma \mathrm{Ad}_T^T\)으로 변환. 이게 SLAM의 “covariance frame change” 식.

## 8. 로보틱스 응용

### Pose graph optimization

각 edge: \(r_{ij} = \log(Z_{ij}^{-1}T_i^{-1}T_j)^\vee\). 이 residual의 Jacobian (\(T_i, T_j\) 에 대한 미분)이 adjoint 형태로 나옴. covariance frame 변환도 adjoint. Week 12.

### EKF on SE(3)

state \(T \in SE(3)\), covariance \(\Sigma \in \mathbb{R}^{6\times 6}\) (tangent space). predict step에서 motion model이 left/right perturbation 형태이면 covariance가 adjoint 변환.

### Visual-inertial odometry

IMU integration \(T \leftarrow T \exp(\mathcal{V}_b dt)\) — right perturbation. 카메라 측정의 noise는 world frame에서 정의 → left. 두 frame 사이 변환에 adjoint 필요.

### Jacobian variants (Week 9)

space Jacobian \(J_s\)와 body Jacobian \(J_b\)의 column이 각각 space / body screw. \(J_s = \mathrm{Ad}_T J_b\).

### Impedance control (Week 11)

end-effector wrench \(\mathcal{F}\)와 joint torque \(\tau\)의 관계 \(\tau = J^T \mathcal{F}\). wrench도 frame을 바꾸면 adjoint transpose로 변환.

## 9. 수학적 위치: 로봇 개념과 수학 개념의 매핑

| 로봇에서 본 개념 | 수학에서의 이름 | 왜 중요한가 |
|---|---|---|
| body ↔ space twist 변환 | Adjoint representation \(\mathrm{Ad}_T\) | 같은 vector의 frame change |
| body / space Jacobian 변환 | \(\mathrm{Ad}_T\)의 직접 적용 | Week 9 |
| covariance frame change | \(\mathrm{Ad}_T \Sigma \mathrm{Ad}_T^T\) | tangent space의 bilinear form 변환 |
| pose error의 합성 (\(T_1^{-1}T_2 \cdot T_2^{-1}T_3 = T_1^{-1}T_3\))의 tangent 효과 | BCH formula | 작은 변화 누적의 비가환 보정 |
| 자동차 평행주차 (sidebar) | Lie bracket / distribution | iterated bracket이 reachable space를 채움 |
| left / right perturbation 선택 | left / right invariant trivialization | noise 모델의 frame 선택 |

## 10. 미분기하 / 리만기하 연결

### Adjoint representation

\(\mathrm{Ad}: G \to GL(\mathfrak{g})\), \(T \mapsto \mathrm{Ad}_T\). 이건 Lie group이 자기 자신의 Lie algebra에 자연스러운 action을 갖는다는 사실의 표현. **모든 행렬 Lie group이 adjoint를 가짐. \(SE(3)\)에서는 6×6 행렬로 명시적.**

### BCH의 수학적 의미

\(\log \circ \exp\): 일반적으로 항등이 아님 (group이 비가환이면). BCH는 그 “정확한 보정 series”. 무한 시리즈이지만 첫 몇 항만으로도 1차/2차 정확도 충분.

### Lie bracket = 1-parameter subgroup의 commutator

\([X, Y]\)를 “\(\exp(tX), \exp(tY)\)의 commutator \(\exp(tX)\exp(tY)\exp(-tX)\exp(-tY)\)의 \(t^2\) 항 계수”로 보는 관점이 있음. 이것이 nonholonomic 시스템의 reachability와 연결.

### Riemannian 관점 (sidebar)

\(SO(3)\)은 bi-invariant metric을 가지므로 그 위의 “지름길 곡선 (geodesic)”이 단순히 \(\exp([\omega]t)\) 형태로 나옴. \(SE(3)\)은 그렇지 않아서 geodesic이 단순 screw가 아님 (metric에 의존).

## 11. 로봇러닝 연구 연결

- **EKF / UKF on Lie groups**: state \(T\), covariance \(\Sigma\). predict / update가 모두 adjoint로 옷 갈아입음. iSAM, GTSAM 같은 SLAM 백엔드의 안쪽에서 일어나는 일.
- **Equivariant policy의 implementation**: input의 group transform이 output을 \(\mathrm{Ad}\)로 변환하도록 강제. SE(3) equivariant networks의 정확한 정의.
- **Diffusion model on Lie groups**: noise schedule을 left / right invariant 중 어디서 정의할지의 선택. 학습 안정성에 영향.
- **RL with rotational state**: state covariance를 estimate할 때 (e.g. asymmetric critic) tangent space에서 covariance를 다루는 게 자연스러움.
- **Sim-to-real / domain randomization**: 객체의 pose에 SE(3) noise를 적용. left perturbation (world에서의 noise) vs right perturbation (body에서의 noise) 선택이 학습 효과에 영향.

## 12. 연습문제와 상세 풀이

### 문제 1. Adjoint composition

\(\mathrm{Ad}_{T_1 T_2} = \mathrm{Ad}_{T_1}\mathrm{Ad}_{T_2}\)를 증명하라.

**풀이.**
\(\mathrm{Ad}_{T_1 T_2}(X) = T_1 T_2 X (T_1 T_2)^{-1} = T_1(T_2 X T_2^{-1})T_1^{-1} = \mathrm{Ad}_{T_1}(T_2 X T_2^{-1}) = \mathrm{Ad}_{T_1}\mathrm{Ad}_{T_2}(X)\). 모든 \(X \in \mathfrak{se}(3)\)에 대해 성립 → 행렬 등식. ✓

### 문제 2. \(\mathrm{Ad}_{T^{-1}} = (\mathrm{Ad}_T)^{-1}\)

직접 보여라.

**풀이.**
문제 1에서 \(\mathrm{Ad}_{T T^{-1}} = \mathrm{Ad}_T \mathrm{Ad}_{T^{-1}}\). 좌변 = \(\mathrm{Ad}_I\). \(\mathrm{Ad}_I(X) = I X I = X\) → \(\mathrm{Ad}_I = I\). 따라서 \(\mathrm{Ad}_T \mathrm{Ad}_{T^{-1}} = I\), \(\mathrm{Ad}_{T^{-1}} = (\mathrm{Ad}_T)^{-1}\). ✓

### 문제 3. Right perturbation의 covariance가 left에서 보면

\(T' = T \exp(\xi^\wedge)\), \(\xi \sim \mathcal{N}(0, \Sigma)\). \(\eta = \log(T'T^{-1})^\vee\) (left perturbation의 vector form)의 분포를 구하라 (1차 근사).

**풀이.**
\(T' = T\exp(\xi^\wedge) = \exp((\mathrm{Ad}_T\xi)^\wedge)T\) (예제 4와 같은 관계). 따라서 \(\eta = \mathrm{Ad}_T\xi\). \(\eta\)는 linear transform of Gaussian → \(\eta \sim \mathcal{N}(0, \mathrm{Ad}_T\Sigma\mathrm{Ad}_T^T)\).

이게 “covariance frame change” 공식. SLAM에서 매우 자주 사용.

### 문제 4. BCH 2차 항의 효과

\(X, Y \in \mathfrak{so}(3)\), \(X = (0, 0, \pi/4), Y = (\pi/4, 0, 0)\) (각각 z, x축 \(\pi/4\) 회전). \(\log(\exp X \exp Y)\)와 \(X + Y\)의 차이를 BCH 1차 보정으로 추정.

**풀이.**
\([X, Y]\): \([X, Y] = XY - YX\). \(\mathfrak{so}(3)\)에서 \([[\omega_1], [\omega_2]] = [\omega_1 \times \omega_2]\). \(\omega_1 \times \omega_2 = (0,0,\pi/4) \times (\pi/4, 0, 0) = (0, \pi^2/16, 0)\). 따라서 \([X, Y]\)에 대응하는 vector는 \((0, \pi^2/16, 0)\). 보정 \(\frac{1}{2}[X, Y] = (0, \pi^2/32, 0) \approx (0, 0.308, 0)\).

\(X + Y = (\pi/4, 0, \pi/4) \approx (0.785, 0, 0.785)\). 결과 ≈ \((0.785, 0.308, 0.785)\). 직접 \(\exp X \exp Y\)을 행렬곱한 다음 log 한 것과 (작은 회전 아니므로) 1차로는 약간 다를 수 있음 — 그래도 “더하기 + 보정”의 그림은 정확.

(실제 수치 결과는 더 깊은 BCH 항이 필요. 이 예제는 “1차 보정이 어디 어떻게 들어가는지”의 감각 확보용.)

### 문제 5. \(p \times \omega\) 공식과 강체역학

강체의 한 점 \(r\) (body frame)에서의 속도를 계산. body twist \(\mathcal{V}_b = (\omega, v)\)일 때, 점 \(r\)의 (body frame에서의) 속도는 \(v_{\text{point}} = v + \omega \times r\)임을 보여라.

**풀이.**
점이 body frame에서 고정 → 그 점의 위치 (homogeneous) \(p_b = (r, 1)\). world frame에서: \(p_w = T(t) p_b\). 미분: \(\dot p_w = \dot T p_b = T[\mathcal{V}_b]p_b = T \begin{bmatrix} [\omega]r + v \\ 0 \end{bmatrix}\). \(T\) 적용 = \(R\)을 곱함 (회전 후, world에서 본 vector). 그러나 우리가 묻는 건 “body frame에서 본 그 점의 속도” — \(T^{-1}\dot p_w\)의 spatial 부분 = \([\omega]r + v = \omega \times r + v\). ✓

이게 강체역학의 표준 공식. adjoint의 \([p]R\) 항이 정확히 이 “\(p\)에서 회전 + 병진”의 형식화.

## 13. 다음 주와의 연결

이번 주: adjoint, BCH, perturbation, (sidebar) Lie bracket. 다음 주(Week 8)는 이 기초 위에 **manipulator forward kinematics**를 PoE formula로 다룬다.

- 각 joint를 “하나의 screw axis와 그 위의 운동량 \(\theta_i\)”로 표현.
- FK = \(T(\theta) = e^{[S_1]\theta_1}\cdots e^{[S_n]\theta_n} M\), space form.
- 또는 body form. 두 form 사이 변환은 정확히 이번 주 adjoint.

미리 풀어둘 것: 2R planar arm을 그리고 “joint 1과 joint 2 각각의 screw axis가 무엇인지” 적어보기. 둘 다 z축 회전이고, joint 1은 origin에 있고 joint 2는 link 1 끝에 있다. 이 axis들을 \((\omega, v) = (\hat z, -\hat z \times q)\) 형태로 정확히 어떻게 쓰는지가 다음 주 첫 5분.
