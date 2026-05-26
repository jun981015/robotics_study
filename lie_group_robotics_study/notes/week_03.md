# Week 3: SO(3): Rotation Matrix와 Angular Velocity

## 1. 학습 목표

- 회전을 “rotation matrix”로 적는 것이 왜 자연스러운지, 그리고 그 표현이 어떤 제약을 갖는지 설명할 수 있다.
- \(SO(3)\)이 manifold이자 Lie group이라는 사실을 받아들이고, 그 자유도가 3이라는 것을 “손계산”으로 보일 수 있다.
- \(R(t)R(t)^T = I\)를 미분해서 \(\dot R R^T \in \mathfrak{so}(3)\)임을 직접 유도할 수 있다.
- body / space angular velocity의 두 정의를 알고, 둘이 같은 회전을 어느 frame에서 본 것인지 말할 수 있다.
- skew-symmetric matrix와 \(\mathbb{R}^3\) vector를 잇는 hat / vee 표기를 자연스럽게 쓴다.

## 2. Why this matters

“회전”은 로봇에서 가장 자주 나오는 비-유클리드 객체다.

- 6-DOF arm의 end-effector orientation, mobile robot의 heading, IMU의 자세, 카메라의 view direction — 전부 회전이다.
- 그런데 회전은 “벡터”가 아니다. 두 회전의 “덧셈”은 의미가 없다. “회전의 합성”이 group 곱셈으로만 정의된다.
- 그러나 **순간 각속도(angular velocity)**는 벡터처럼 다룰 수 있다. \(\omega_x, \omega_y, \omega_z\) 세 성분으로 적는다.

이 두 가지 사실 사이의 다리가 “\(\dot R\)을 \(R\)로 어떻게 옮기는가” 즉 \(\dot R R^T\) 또는 \(R^T \dot R\)이다. 이 한 줄을 깊이 이해하는 것이 SO(3) 학습의 핵심.

이번 주는 본격적으로 Lie group 계산에 들어가는 첫 주차다. 다음 주의 hat / vee, exp / log, Rodrigues formula는 모두 이번 주의 \(\dot R R^T \in \mathfrak{so}(3)\) 위에 올라간다.

## 3. 읽을 범위

- **Modern Robotics**: Ch.3.2.1 “Rotation Matrices”, Ch.3.2.2 도입부.
- **Barfoot**: §6.2 (rotation matrix), §7.1.1, §7.1.2 (SO(3) 소개).
- **Lee**: Ch.7 “Lie Groups” 도입부 한두 문단 (정의문 위주). 필요할 때만.

## 4. 핵심 정의

### 정의 1. Special Orthogonal Group \(SO(3)\)

- **직관**: 3D에서 점들 사이의 거리와 방향(handedness)을 보존하는 회전들의 집합.
- **정확한 정의**:
\[
SO(3) = \{R \in \mathbb{R}^{3\times 3} : R^T R = I,\ \det R = 1\}.
\]
- **로봇에서의 의미**: orientation을 표현하는 거의 모든 곳 — base ↔ end-effector frame, world ↔ body frame, sensor frame 변환.

### 정의 2. SO(3) is a Lie Group

- **직관**: manifold + 매끄러운 group 곱셈.
- **약식 사실**: \((R_1, R_2) \mapsto R_1 R_2\)와 \(R \mapsto R^{-1} = R^T\)는 모두 smooth. 그래서 \(SO(3)\)는 Lie group.
- **로봇에서의 의미**: frame composition (\(T_{ab} \cdot T_{bc} = T_{ac}\)의 회전 부분)은 group 곱셈. 이것이 매끄럽다 = derivative를 마음대로 취할 수 있다.

### 정의 3. Lie Algebra \(\mathfrak{so}(3)\)

- **직관**: identity에서의 tangent space.
- **정확한 정의**:
\[
\mathfrak{so}(3) = T_I SO(3) = \{ [\omega] \in \mathbb{R}^{3\times 3} : [\omega]^T = -[\omega] \}.
\]
- **로봇에서의 의미**: angular velocity \(\omega \in \mathbb{R}^3\)이 “사는 곳”의 행렬 버전. 모든 순간 회전 운동은 여기에 들어 있다.

### 정의 4. Hat / Vee map

- **직관**: skew-symmetric matrix와 vector \(\omega \in \mathbb{R}^3\)을 1:1 대응시키는 표기.
- **정의**:
\[
[\omega] = \hat\omega = \begin{bmatrix} 0 & -\omega_3 & \omega_2 \\ \omega_3 & 0 & -\omega_1 \\ -\omega_2 & \omega_1 & 0 \end{bmatrix}, \quad ([\omega])^\vee = \omega.
\]
- **로봇에서의 의미**: 각속도를 vector로 적든 skew matrix로 적든 두 표현 자유롭게 오갈 수 있게 함. 또한 \([\omega] v = \omega \times v\) (cross product의 행렬 표현).

### 정의 5. Body / Space Angular Velocity

\(R(t) \in SO(3)\)의 곡선에 대해:

- **Space angular velocity**: \([\omega_s] = \dot R R^{-1}\).
- **Body angular velocity**: \([\omega_b] = R^{-1} \dot R\).

직관:
- \(\omega_s\): 회전을 “world frame에서 봤을 때” 어떻게 회전하는가 (이 회전축이 world frame 좌표).
- \(\omega_b\): 회전을 “body frame에서 봤을 때” 어떻게 회전하는가 (이 회전축이 body frame 좌표).

두 표현은 같은 물리적 운동의 다른 좌표 표현이다.

## 5. 핵심 공식

### 공식 1. \(R^T R = I\)에서 skew 유도

\(R(t)R(t)^T = I\)를 미분하면:

\[
\dot R(t) R(t)^T + R(t) \dot R(t)^T = 0,
\]
\[
\dot R R^T = -(R \dot R^T) = -(\dot R R^T)^T.
\]

따라서 \(\dot R R^T\)는 skew-symmetric. 즉 \([\omega_s] := \dot R R^T \in \mathfrak{so}(3)\).

이 한 줄이 “rotation의 derivative는 skew-symmetric”의 본체.

### 공식 2. Body angular velocity

같은 식 \(R^T R = I\)에서 좌측 미분의 위치만 바꾸면:

\[
R^{-1}\dot R = R^T \dot R = -\dot R^T R = -(R^T \dot R)^T.
\]

따라서 \([\omega_b] := R^T \dot R \in \mathfrak{so}(3)\).

### 공식 3. Body ↔ Space 변환

\([\omega_s] = R [\omega_b] R^T\), 또는 vector 형태로:
\[
\omega_s = R \omega_b, \quad \omega_b = R^T \omega_s.
\]

이게 “같은 운동을 다른 frame에서 본” 것의 변환 식. Week 7의 adjoint의 SO(3) 버전.

### 공식 4. Cross product의 행렬화

임의의 \(\omega, v \in \mathbb{R}^3\)에 대해:

\[
[\omega] v = \omega \times v.
\]

증명: 양변을 성분으로 적어 보면 같다. 손계산 추천.

### 공식 5. \(\dot R = R [\omega_b] = [\omega_s] R\)

위 두 식을 \(\dot R\)에 대해 풀면

\[
\dot R = R [\omega_b], \quad \dot R = [\omega_s] R.
\]

같은 식이다. 첫 번째는 “body frame 표현 \(\omega_b\)로 적은 운동방정식”, 두 번째는 “space frame 표현 \(\omega_s\)로 적은 운동방정식”.

### 공식 6. \(SO(3)\)의 manifold 차원

\[
\dim SO(3) = 3.
\]

Week 2의 “regular value의 preimage” 논증으로 확인했음 (예제 5). 9개 표현 — 6개 제약 = 3개 자유도.

## 6. 손계산 예제

### 예제 1. \(R(t)R(t)^T = I\)의 미분 직접 적기

\(R(t) = \begin{bmatrix} \cos t & -\sin t & 0 \\ \sin t & \cos t & 0 \\ 0 & 0 & 1 \end{bmatrix}\) (z축 회전, \(\omega = (0,0,1)\)).

\(\dot R(t) = \begin{bmatrix} -\sin t & -\cos t & 0 \\ \cos t & -\sin t & 0 \\ 0 & 0 & 0 \end{bmatrix}\).

\(\dot R R^T = \begin{bmatrix} -\sin t & -\cos t & 0 \\ \cos t & -\sin t & 0 \\ 0 & 0 & 0 \end{bmatrix} \begin{bmatrix} \cos t & \sin t & 0 \\ -\sin t & \cos t & 0 \\ 0 & 0 & 1 \end{bmatrix}\)

\(= \begin{bmatrix} -\sin t \cos t + \cos t \sin t & -\sin^2 t - \cos^2 t & 0 \\ \cos^2 t + \sin^2 t & \cos t \sin t - \sin t \cos t & 0 \\ 0 & 0 & 0 \end{bmatrix} = \begin{bmatrix} 0 & -1 & 0 \\ 1 & 0 & 0 \\ 0 & 0 & 0 \end{bmatrix}\).

skew-symmetric. vee를 취하면 \(\omega_s = (0, 0, 1)\). 예상대로 “z축 단위 회전”.

### 예제 2. body angular velocity

같은 \(R(t)\)에 대해 \(R^T \dot R\)을 계산하자. 위와 같은 곱셈을 순서만 바꿔서 하면

\(R^T \dot R = \begin{bmatrix} 0 & -1 & 0 \\ 1 & 0 & 0 \\ 0 & 0 & 0 \end{bmatrix} = \begin{bmatrix} 0 & -\omega_3 & \omega_2 \\ \omega_3 & 0 & -\omega_1 \\ -\omega_2 & \omega_1 & 0 \end{bmatrix}\)에서 \(\omega_b = (0, 0, 1)\).

이 예제에서는 \(\omega_b = \omega_s = (0,0,1)\)인데, 이유는 회전축이 “body frame과 space frame에서 같은 방향”이기 때문 (단순 z축 회전). 일반적으로는 \(\omega_b \neq \omega_s\). 다음 예제.

### 예제 3. body / space velocity의 차이가 나는 경우

\(R(t) = R_x(\pi/2) \cdot R_z(t)\) 형태의 회전을 상상하자. 즉 “먼저 x축으로 90도 돌린 다음, 그 회전한 frame 안에서 z축으로 \(t\)만큼 도는” 운동.

body frame에서의 회전축은 그대로 z축 → \(\omega_b = (0, 0, 1)\).

space frame에서 본 회전축은 “원래 z축이 회전 후 어디로 갔는지”에 따라 결정. \(R_x(\pi/2)\)는 z축을 y축으로 옮기므로 \(\omega_s = R_x(\pi/2) \omega_b = (0, 1, 0)\).

같은 물리적 운동, 다른 frame, 다른 좌표. 이게 body / space 구분의 핵심.

### 예제 4. \([\omega] v = \omega \times v\) 검증

\(\omega = (1, 2, 3), v = (4, 5, 6)\).

\([\omega] = \begin{bmatrix} 0 & -3 & 2 \\ 3 & 0 & -1 \\ -2 & 1 & 0 \end{bmatrix}\).

\([\omega] v = (-3 \cdot 5 + 2 \cdot 6, 3 \cdot 4 - 1 \cdot 6, -2 \cdot 4 + 1 \cdot 5) = (-15 + 12, 12 - 6, -8 + 5) = (-3, 6, -3)\).

\(\omega \times v = (2 \cdot 6 - 3 \cdot 5, 3 \cdot 4 - 1 \cdot 6, 1 \cdot 5 - 2 \cdot 4) = (-3, 6, -3)\).

일치.

### 예제 5. \(R(t)R(t)^T = I\)를 한 번 더, 다른 곡선

\(R(t) = \exp(t[\omega])\), \(\omega = (1, 0, 0)\)의 경우. 이 경우 \(\dot R = [\omega] R\), \(\dot R R^T = [\omega]\). 따라서 \(\omega_s = (1, 0, 0)\). \(R^T \dot R = R^T [\omega] R\). 그런데 \([\omega]\)와 \(R\)가 같은 회전축을 공유하면 commute → \(R^T [\omega] R = [\omega]\). 따라서 \(\omega_b = \omega_s = (1, 0, 0)\).

회전축과 회전 그 자체가 같은 axis를 공유할 때만 body = space.

## 7. 구조적 해석

### (a) \(R\)는 9개 숫자이지만 자유도 3

\(R^T R = I\)는 \(3 \times 3 = 9\)개의 식이지만 그 행렬은 symmetric, 그래서 독립 식의 개수는 \((3+1)\cdot 3 / 2 = 6\). \(\det R = \pm 1\)에서 \(+1\) 선택까지 하면 자유도 = \(9 - 6 = 3\).

### (b) Lie algebra는 vector space

\(\mathfrak{so}(3)\)는 “3개의 독립 basis matrix의 linear combination”으로 이루어진 vector space. 그래서 \(\omega \in \mathbb{R}^3\)와 한 줄로 동치.

이걸 보면 “rotation matrix는 vector가 아니다”와 “angular velocity는 vector다”가 어떻게 동시에 성립하는지 보인다. **identity에서 SO(3)의 tangent space가 \(\mathbb{R}^3\)와 동형**이기 때문.

### (c) Body와 Space는 같은 운동의 좌표 다른 표현

물리적 “지금 어떻게 돌고 있는가”는 frame-free. 다만 그 정보를 적을 때 어느 frame을 써서 좌표로 적느냐가 body vs space의 차이.

비유: 같은 바람을 “지구 좌표계”와 “비행기 자기 자신 좌표계”에서 적으면 좌표값이 다르다. 그러나 바람 자체는 하나.

### (d) Velocity는 점 \(R\)에서의 tangent vector

\(\dot R \in T_R SO(3)\). 그런데 우리는 매번 “\(R\)에서의 tangent space”를 따로 다루기 귀찮으므로, **\(R^{-1}\)을 곱해 identity tangent space로 옮긴다**. 이게 left-trivialization. \(\omega_b = R^{-1}\dot R\)이 그 결과.

“tangent space를 identity로 모은다”는 트릭은 Lie group이 manifold일 뿐 아니라 group 구조를 가져서 가능. 그래서 모든 점의 tangent space를 \(\mathfrak{g} = T_e G\) 하나로 통일할 수 있다.

## 8. 로보틱스 응용

### Manipulator end-effector orientation

end-effector pose는 \((R, p)\). \(R \in SO(3)\). 우리는 angular velocity를 보통 body frame에서 적는다 (\(\omega_b\)): joint velocity가 body frame angular velocity를 정의하기 쉽기 때문 (실은 PoE 표현에서 body Jacobian이 자연스러움 — Week 9).

### IMU의 gyroscope

IMU의 자이로는 정확히 body angular velocity \(\omega_b\)를 측정한다. 그래서 attitude integration은 \(\dot R = R[\omega_b]\)을 푸는 문제 (Week 4의 exp map으로 깨끗하게 정리됨).

### Visual odometry, camera rotation

카메라의 attitude estimation. 두 프레임 사이의 회전을 추정하는 것은 \(R \in SO(3)\)을 추정하는 문제. log map (Week 4)으로 axis-angle 형태로 update.

### Robot learning에서 회전 출력

policy가 “end-effector를 어떻게 회전시킬지”를 출력해야 할 때:
- 출력이 quaternion → unit norm 보장 + sign 모호성 처리.
- 출력이 axis-angle → \(\theta = 0\) 근처 단일성 문제.
- 출력이 6D continuous rep (Zhou 2019) → SO(3) 위 chart 문제 해소.
- 출력이 “body angular velocity → integrate” → 안정적이지만 step size 작아야 함.

선택은 task와 horizon에 따라 다르다.

## 9. 수학적 위치: 로봇 개념과 수학 개념의 매핑

| 로봇에서 본 개념 | 수학에서의 이름 | 왜 중요한가 |
|---|---|---|
| rotation matrix \(R\) | matrix Lie group \(SO(3)\)의 원소 | 곱셈이 group operation, 매끄러움 |
| angular velocity \(\omega\) | \(T_I SO(3) = \mathfrak{so}(3)\)의 원소 (vee 후 \(\mathbb{R}^3\)) | velocity는 vector space에 산다 |
| \(\dot R R^T\) | left-invariant identification of \(T_R SO(3) \to \mathfrak{so}(3)\) | tangent를 identity로 옮기는 표준 트릭 |
| body / space angular velocity | left / right trivialization | 같은 tangent vector의 두 좌표 표현 |
| skew matrix \([\omega]\) | \(\mathfrak{so}(3)\)의 표준 표현 | hat / vee로 vector ↔ matrix 자유 변환 |
| “rotation 빼기”의 무의미함 | vector space 연산이 아님 | error는 log map으로 정의해야 함 (Week 4) |

## 10. 미분기하 / 리만기하 연결

\(SO(3)\)은 다음 세 가지 객체로 동시에 이해된다.

1. **Matrix Lie group**: \(GL(3, \mathbb{R})\)의 부분군. group 곱과 inverse가 매끄러움.
2. **Embedded submanifold of \(\mathbb{R}^{3\times 3}\)**: \(F(R) = R^TR\), \(F^{-1}(I)\)의 한 성분.
3. **Compact 3-manifold without boundary**: 위상적으로 \(\mathbb{RP}^3\) (실사영공간 3차원). 이건 “단순연결 아님”을 보여주는데, 그래서 \(SO(3)\) 위의 closed curve 중에서는 “감을 수 없는 것”이 있다.

이번 주의 핵심 미분기하 사실:

> **\(T_I SO(3) = \mathfrak{so}(3) = \{3\times 3\text{ skew-symmetric matrices}\}\), \(\dim = 3\).**

이게 Lie algebra라는 이름을 얻는 이유는 “bracket operation \([A, B] = AB - BA\)이 닫혀 있어서” (즉 \(A, B \in \mathfrak{so}(3) \Rightarrow [A,B] \in \mathfrak{so}(3)\)). 다만 이 bracket의 의미는 Week 7 sidebar에서 다룬다.

### Riemannian metric 한 줄

\(SO(3)\) 위에 “자연스러운” 내적을 줄 수 있다: \(\langle [\omega_1], [\omega_2] \rangle = \omega_1^T \omega_2\) (또는 \(\frac{1}{2}\mathrm{tr}([\omega_1]^T [\omega_2])\)). 이게 bi-invariant metric. Week 11에서 mass matrix의 일반화로 다시 등장.

## 11. 로봇러닝 연구 연결

- **Continuous rotation rep (Zhou 2019)**: 9D rotation matrix의 처음 두 열만 출력하고 Gram-Schmidt로 SO(3)에 투영. SO(3)이 single chart로 안 덮인다는 사실(이번 주의 핵심)과 직결.
- **Attitude estimation in legged / drone RL**: state에 quaternion 4개를 그대로 넣으면 sign ambiguity 발생. \(R\)을 9개 그대로 넣거나, 2개 column만 넣는 경우가 많음.
- **Equivariant policy / SO(3)-equivariance**: input의 회전에 대해 output이 같은 방식으로 회전. 이걸 보장하려면 회전이 group action으로 표현돼야 함.
- **Pose loss**: 두 회전 사이 손실을 \(\|\log(R_1^T R_2)^\vee\|^2\)로 쓰는 것이 자연스럽다 (Week 4의 log map). MSE는 \(SO(3)\) 위에서 잘못된 거리.

## 12. 연습문제와 상세 풀이

### 문제 1. 회전 합성의 비가환성

\(R_x(\pi/2)\), \(R_z(\pi/2)\)을 적고, \(R_x R_z\)와 \(R_z R_x\)가 서로 다름을 보여라.

**풀이.**
\(R_x(\pi/2) = \begin{bmatrix} 1 & 0 & 0 \\ 0 & 0 & -1 \\ 0 & 1 & 0 \end{bmatrix}\), \(R_z(\pi/2) = \begin{bmatrix} 0 & -1 & 0 \\ 1 & 0 & 0 \\ 0 & 0 & 1 \end{bmatrix}\).

\(R_x R_z = \begin{bmatrix} 1 & 0 & 0 \\ 0 & 0 & -1 \\ 0 & 1 & 0 \end{bmatrix} \begin{bmatrix} 0 & -1 & 0 \\ 1 & 0 & 0 \\ 0 & 0 & 1 \end{bmatrix} = \begin{bmatrix} 0 & -1 & 0 \\ 0 & 0 & -1 \\ 1 & 0 & 0 \end{bmatrix}\).

\(R_z R_x = \begin{bmatrix} 0 & -1 & 0 \\ 1 & 0 & 0 \\ 0 & 0 & 1 \end{bmatrix} \begin{bmatrix} 1 & 0 & 0 \\ 0 & 0 & -1 \\ 0 & 1 & 0 \end{bmatrix} = \begin{bmatrix} 0 & 0 & 1 \\ 1 & 0 & 0 \\ 0 & 1 & 0 \end{bmatrix}\).

다르다. \(SO(3)\)가 비가환 group.

### 문제 2. \(\det R = 1\)에서 \(\dot{(\det R)} = 0\) 직접 확인

Jacobi formula: \(\frac{d}{dt}\det R(t) = \det R \cdot \mathrm{tr}(R^{-1}\dot R)\). \(\det R = 1\)이고 \(R^{-1}\dot R = [\omega_b]\) is skew → \(\mathrm{tr}([\omega_b]) = 0\). 따라서 \(\frac{d}{dt}\det R = 0\), \(\det R \equiv 1\) 유지.

이 사실이 의미: \(\dot R = R[\omega_b]\)로 적분해 나가도 \(R\)이 \(SO(3)\)를 떠나지 않음. integrator를 짤 때 안심.

### 문제 3. body와 space의 변환

\(R = R_x(\pi/2)\), \(\omega_b = (0, 0, 1)\). \(\omega_s\)를 계산하라.

**풀이.**
\(\omega_s = R \omega_b = \begin{bmatrix} 1 & 0 & 0 \\ 0 & 0 & -1 \\ 0 & 1 & 0 \end{bmatrix} \begin{bmatrix} 0 \\ 0 \\ 1 \end{bmatrix} = \begin{bmatrix} 0 \\ -1 \\ 0 \end{bmatrix}\).

해석: body z축이 world 좌표에서 \(-y\) 방향을 향함. 그래서 body z축 회전이 world에서는 \(-y\)축 회전.

### 문제 4. Hat / Vee 항등식

임의 \(R \in SO(3)\)에 대해 \(R[\omega]R^T = [R\omega]\)임을 보여라.

**풀이.**
양변에 임의 \(v \in \mathbb{R}^3\)을 작용:
- 좌변: \(R[\omega]R^T v = R(\omega \times (R^Tv)) = R\omega \times v\) (rotation은 cross product를 보존하는 성질).
- 우변: \([R\omega]v = (R\omega) \times v\).

같다. 따라서 행렬 등식 성립.

(이 항등식은 Week 7 adjoint의 special case다.)

### 문제 5. Trace identity

\(R \in SO(3)\), \(\theta\)가 회전각일 때 \(\mathrm{tr}(R) = 1 + 2\cos\theta\)임을 axis-aligned 회전에서 보여라.

**풀이.**
\(R = \text{rotation about z by }\theta\), \(\mathrm{tr}(R) = \cos\theta + \cos\theta + 1 = 1 + 2\cos\theta\). 임의의 축 회전 \(R = U R_z(\theta) U^T\) (\(U \in SO(3)\))에 대해 trace는 conjugation invariant → 같은 결과. 따라서 모든 \(R \in SO(3)\)에 대해 \(\cos\theta = (\mathrm{tr}(R) - 1)/2\). Week 4의 log map 공식의 출발점.

## 13. 다음 주와의 연결

이번 주: \(SO(3)\) 정의, \(\dot R R^T \in \mathfrak{so}(3)\), body / space angular velocity. 다음 주(Week 4)는 이 위에 다음을 쌓는다.

- **Exp map**: \(\mathfrak{so}(3) \to SO(3)\), \([\omega] \mapsto e^{[\omega]}\). axis-angle을 rotation matrix로 “끌어올린다”.
- **Log map**: 역사상. rotation matrix에서 axis-angle을 “끌어내린다”.
- **Rodrigues formula**: \(e^{[\hat\omega]\theta} = I + \sin\theta[\hat\omega] + (1 - \cos\theta)[\hat\omega]^2\). 손계산 가능 형태.
- **Pose error**: 두 회전 사이의 차이를 \(\log(R_1^T R_2)^\vee\)로 정의 → vector residual.

미리 풀어둘 것: \([\hat\omega]^3 = -[\hat\omega]\) (단위 axis에 대해)임을 직접 계산. 이게 Rodrigues 도출의 핵심.
