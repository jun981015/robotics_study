# Week 1: Configuration Space와 Manifold 감각

## 1. 학습 목표

- 로봇의 “상태”를 표현할 때 왜 \(\mathbb{R}^n\) 한 곳에서 다 끝나지 않는지 감을 잡는다.
- 자유도(degrees of freedom, DOF)와 표현 차원(representation dimension)이 다르다는 것을 구분한다.
- “Configuration space는 manifold다”라는 말이 무슨 의미인지, 만질 수 있는 예제 (planar arm, mobile robot, 6-DOF arm)로 이해한다.
- topology가 다르면 plan / learn / estimate 알고리즘이 어떻게 바뀌어야 하는지 한두 줄로 말할 수 있다.

## 2. Why this matters

로봇 코드를 처음 짤 때, 우리는 자연스럽게 “관절 각도 벡터 \(q \in \mathbb{R}^n\)을 잡고, 그 위에서 학습 / 제어 / planning을 한다”라고 생각한다. 사실 이게 잘 동작하는 경우가 꽤 많다 — 6-DOF arm을 joint space에서 PD 제어할 때, observation을 7차원 vector로 그냥 던질 때.

문제는 다음 순간에 터진다.

1. **각도가 \(2\pi\)를 넘어가는 순간.** \(0.01\) rad과 \(2\pi - 0.01\) rad은 “거의 같은 자세”인데 vector 거리로는 멀다.
2. **end-effector pose를 출력해야 하는 순간.** position은 \(\mathbb{R}^3\)인데 orientation은? quaternion 4개? euler 3개? rotation matrix 9개? 학습 목표를 어떻게 잡지?
3. **자동차/드론을 control할 때.** 자동차는 “옆으로 못 움직인다”라는 제약이 있다. 그런데 평행주차는 가능하다. 어떻게?
4. **두 pose의 “차이”를 잴 때.** \(R_1 - R_2\)는 SO(3)의 원소가 아니다. quaternion 차이는?

이 문제들이 공유하는 단 하나의 원인: **로봇의 상태가 사는 공간은 \(\mathbb{R}^n\)이 아니라 그것보다 더 일반적인 “manifold”다.**

이번 주는 그 “manifold다”라는 직관을 본격적인 정의 없이 “감각”으로 잡는 데에 집중한다. 수학적 정식 정의는 Week 2에서 챙긴다.

## 3. 읽을 범위

- **Modern Robotics**: Ch.2 (Configuration Space). 특히 §2.1 — 2.3. 자유도, configuration의 종류, topology를 사례로 본다.
- **Barfoot**: 깊게 읽을 필요는 없지만, §6.1을 슬쩍 — 3D pose를 어떻게 “표현”할 수 있는지 큰 그림.
- **Lee**: 아직 펴지 않는다. 다음 주에.

## 4. 핵심 정의

이번 주의 정의는 모두 “약식”이다. 형식적인 정의는 다음 주.

### 정의 1. Configuration

- **직관**: 로봇이 “지금 어떤 자세에 있는지”를 완전히 말해주는 하나의 수치 집합.
- **약식 정의**: 로봇의 모든 부품의 위치를 결정하는 데 필요한 최소한의 변수들의 모음 \(q\).
- **로봇에서의 의미**: 6-DOF arm의 joint angles \(q \in \mathbb{R}^6\), 자유낙하 강체의 pose \((R, p) \in SO(3) \times \mathbb{R}^3\), 모바일 로봇의 \((x, y, \theta)\) 등.

### 정의 2. Configuration Space (C-space)

- **직관**: 가능한 모든 configuration의 집합.
- **약식 정의**: 로봇이 취할 수 있는 모든 \(q\)의 집합 \(\mathcal{C}\).
- **로봇에서의 의미**: planning / control / learning이 사는 본거지. 강화학습의 “state space”와는 약간 다른 개념이지만 (state는 종종 \(q, \dot q\) 둘 다 포함), 일단은 “자세의 공간”으로 본다.

### 정의 3. Degrees of Freedom (DOF)

- **직관**: 독립적으로 움직일 수 있는 방향의 개수.
- **약식 정의**: configuration space \(\mathcal{C}\)의 차원(local dimension).
- **로봇에서의 의미**: 6-DOF arm은 6, 자유 강체는 6, planar mobile robot은 3. 자유도가 표현 차원과 다를 수 있다는 점이 핵심.

### 정의 4. Manifold (informal)

- **직관**: “주위를 확대해서 보면 \(\mathbb{R}^n\)처럼 생긴 공간”.
- **약식 정의**: 각 점 주변이 \(\mathbb{R}^n\)의 한 조각과 (연속적이고 부드럽게) 같은 공간.
- **로봇에서의 의미**: SO(3), SE(3), torus \(T^n\), sphere \(S^2\), \((-\pi, \pi]\)에서 \(2\pi\)를 동치시킨 원 \(S^1\) — 전부 manifold다. 직관적으로 “지구는 둥글지만, 우리 동네는 평평하다”의 일반화.

### 정의 5. Topology of C-space

- **직관**: 그 공간의 “모양” (구멍 있는지, 닫혀 있는지, 연결되어 있는지).
- **약식 설명**: 로봇 종류마다 C-space의 모양이 다르다.
  - 회전 관절 \(n\)개의 arm: \(T^n = S^1 \times \cdots \times S^1\) (n-torus).
  - 평면 mobile robot의 pose: \(SE(2) \cong \mathbb{R}^2 \times S^1\).
  - 자유 강체의 pose: \(SE(3) \cong \mathbb{R}^3 \times SO(3)\).

## 5. 핵심 공식

### 공식 1. 자유도 vs 표현 차원

\[
\dim(\mathcal{C}) \leq \text{(표현에 쓰는 변수의 개수)}.
\]

회전을 9개 숫자(rotation matrix)로 표현하지만 자유도는 3이다. 9개 숫자는 \(R^TR=I\)와 \(\det R=1\)이라는 “6개의 제약” 아래에 살고 있다. \(9 - 6 = 3\)이 자유도다.

### 공식 2. 단순 곱공간 (자유 강체)

\[
\mathcal{C}_{\text{free rigid body}} = \mathbb{R}^3 \times SO(3) \cong SE(3).
\]

position 3, orientation 3 → 자유도 6.

### 공식 3. n-link planar arm

\[
\mathcal{C} = T^n = \underbrace{S^1 \times \cdots \times S^1}_{n \text{ times}}.
\]

자유도는 \(n\). 도넛(2-torus)부터 시작해서 더 높은 차원의 도넛.

### 공식 4. 모바일 로봇

평면 비홀로노믹 자동차:
\[
\mathcal{C} = SE(2) \cong \mathbb{R}^2 \times S^1.
\]

자유도는 3 (x, y, heading)이지만, **순간에 움직일 수 있는 방향**은 2개뿐(전진, 회전). 평행주차에서 옆으로 가는 것은 “이동가능하지만 직접 입력은 못 한다”. 이 미묘함은 Week 7 sidebar에서 다시.

### 공식 5. C-space obstacle decomposition

\[
\mathcal{C} = \mathcal{C}_{\text{free}} \sqcup \mathcal{C}_{\text{obstacle}}.
\]

planning은 \(\mathcal{C}_{\text{free}}\) 위에서 일어난다. RL의 “feasible state”와 비슷한 개념.

## 6. 손계산 예제

### 예제 1. 2R planar arm의 자유도와 C-space

- 두 회전 관절. 각 관절의 각도는 \([0, 2\pi)\), 즉 \(S^1\).
- 따라서 \(\mathcal{C} = S^1 \times S^1 = T^2\), 자유도는 2.
- 만약 우리가 단순히 \(\mathbb{R}^2\)에서 \(q_1, q_2\)를 다룬다면, \((0, 0)\)과 \((2\pi, 0)\)을 별개 점으로 본다. 그러나 물리적으로는 같다.

손으로 그려보기: 평면 위에 가로 \(q_1 \in [0, 2\pi)\), 세로 \(q_2 \in [0, 2\pi)\) 사각형을 그리고, 왼쪽 변과 오른쪽 변을, 위 변과 아래 변을 “동치”로 풀로 붙인다. 도넛이 된다. 이게 \(T^2\).

### 예제 2. PR2 같은 모바일 로봇의 base

- base configuration \((x, y, \theta)\).
- \((x, y) \in \mathbb{R}^2\), \(\theta \in S^1\).
- \(\mathcal{C} = \mathbb{R}^2 \times S^1\). 자유도 3.
- \(\theta\)는 vector가 아니다. \(\theta = 0\)과 \(\theta = 2\pi\)는 같은 방향.

학습 입력으로 \(\theta\)를 그대로 넣지 말고 \((\cos\theta, \sin\theta)\) 두 개를 넣으라는 경험칙은 이 사실의 직접적인 결과다.

### 예제 3. 자유 강체

- pose \((R, p) \in SO(3) \times \mathbb{R}^3\).
- \(R\)의 표현은 9개 숫자지만 자유도는 3.
- \(p\)는 깔끔한 \(\mathbb{R}^3\).
- 총 자유도 6 = 3 (회전) + 3 (병진). 표현 차원은 9 + 3 = 12.

### 예제 4. 자유도 = 0인 “arm”

- 관절이 하나도 없으면 자유도 0. 그래도 base가 어디 있는지에 따라 위치 자유도는 별도로 셈한다.
- 이게 trivial해 보이지만, articulated하지 않은 강체(고정된 조립부품)도 같은 방식으로 계산된다.

### 예제 5. unicycle vs car

- unicycle: \((x, y, \theta)\), 자유도 3, 순간 controllable 방향 2 (전진속도, 회전속도).
- car (조향 포함): \((x, y, \theta, \phi)\) 자유도 4, 순간 controllable 방향 2.

“자유도”는 ‘configuration space의 차원’이고, ‘몇 개의 입력을 동시에 줄 수 있는가’는 별개. 이 차이가 nonholonomy의 본질이다.

## 7. 구조적 해석

이번 주의 핵심 관찰 세 가지.

### (a) 표현은 \(\mathbb{R}^k\)지만, 사는 공간은 더 작다.

Rotation matrix는 \(\mathbb{R}^{3\times 3}\)의 점이지만 SO(3)는 그 안의 3차원 부분집합. 즉, 9개 숫자 중에서 “자유롭게 굴러다닐 수 있는” 방향은 3개. 나머지 6개 방향은 “\(R^T R = I\)와 \(\det = 1\)을 깨면 안 돼”라는 제약에 잠겨 있다.

### (b) 좌표 표현은 임시 도구다.

같은 회전을 quaternion, axis-angle, Euler, rotation matrix 어느 표현으로도 적을 수 있다. 표현은 chart(좌표계)에 불과하다. 회전 그 자체는 표현 독립적인 기하적 대상이다 — 이 사고방식이 Week 2의 manifold 정의로 곧장 이어진다.

### (c) C-space의 topology가 알고리즘을 결정한다.

- RRT를 \(T^2\) 위에서 짤 때, 두 angle의 거리를 \(\min(|a-b|, 2\pi - |a-b|)\)로 쓰는 것은 “이 공간이 \(\mathbb{R}^2\)가 아니라 torus”라서 그런 것.
- DDPG의 action이 “heading angle”일 때 \(\tanh(\cdot)\)으로 잘라서 \([-\pi, \pi]\)로 쓰는 것은 manifold를 \(\mathbb{R}\)로 “억지로 펴는” 행위. 그래서 종종 학습이 불안정해진다.

## 8. 로보틱스 응용

이번 주는 “이런 사례들이 전부 같은 manifold 이야기다”를 모으는 주차.

- **Manipulator FK input**: \(q \in T^n\). C-space가 토러스라서, joint limit이 없으면 RL의 angle action은 wrap-around를 고려해야 한다.
- **Mobile robot localization**: state가 \(SE(2)\) 또는 \(SE(3)\). pose의 평균을 “좌표끼리 평균”으로 잡으면 회전 부분이 깨진다. 이건 Week 12에서 본격적으로 다룬다.
- **Visual servoing**: image feature error vector를 SE(3) command로 어떻게 옮길지가 그 자체로 manifold 위의 mapping.
- **Imitation learning**: end-effector pose trajectory를 학습 데이터로 쓸 때, rotation을 어떤 표현으로 줄 것인지가 학습 성능을 좌우. 9D continuous rotation rep (Zhou 2019)이 그래서 등장한 것.
- **Diffusion policy**: trajectory가 SE(3) 위의 curve일 때, denoiser가 \(\mathbb{R}^6\)에서 동작한다면 manifold ↔ tangent 사이 변환이 어딘가에 들어가 있다는 뜻.

## 9. 수학적 위치: 로봇 개념과 수학 개념의 매핑

| 로봇에서 본 개념 | 수학에서의 이름 | 왜 중요한가 |
|---|---|---|
| joint 각도가 \(2\pi\)에서 wrap-around | \(S^1\) topology | 거리 / 평균 / 평활화가 vector space와 달라짐 |
| arm 전체의 configuration | n-torus \(T^n\) | planning, sampling이 \(\mathbb{R}^n\)이 아닌 곳에서 일어남 |
| 자유 강체 pose | \(SE(3)\) (\(\cong \mathbb{R}^3 \times SO(3)\)) | Week 5부터 이 위의 group operation이 본격 등장 |
| 자유도 vs 표현 차원 | manifold의 dimension vs ambient dimension | rotation matrix가 9개 숫자지만 자유도 3인 이유 |
| 자동차가 옆으로 못 간다 | 입력이 만드는 distribution이 tangent space보다 작다 | Week 7 sidebar의 nonholonomic / controllability |

## 10. 미분기하 / 리만기하 연결

이번 주는 정식 미분기하 정의를 끌어오지 않는다. 다음과 같은 “예고편”만 둔다.

- C-space가 manifold라는 말은, 각 점 주변에서 “좌표계(chart)”를 둘 수 있다는 뜻이다. Week 2.
- 그 chart 위에서 미분이 정의되고, “순간 속도”가 tangent space의 vector로 표현된다. Week 2, 3.
- Lie group이라는 것은 manifold에 곱셈(group operation)이 매끄럽게 정의된 것. \(SO(3)\), \(SE(3)\)이 그 예. Week 3 이후.

수학에서의 위치를 한 문장으로:

> 로봇 configuration space는 일반적으로 smooth manifold이다. 곱(연결, 합성) 연산을 갖는 특별한 경우는 Lie group이고, 그 대표가 \(SO(3)\)과 \(SE(3)\)이다.

## 11. 로봇러닝 연구 연결

연구에서 자주 마주치는 “별것 아닌 것 같지만 사실 manifold 문제”들.

- **Action space 설계**: RL policy가 “heading angle 변화”를 출력할 때, action을 \(\mathbb{R}\)로 두면 \(2\pi\) 근처에서 학습이 깨진다. \(\sin, \cos\) 쌍 또는 “small rotation in body frame”으로 출력하면 안정.
- **VLA의 end-effector pose 출력**: pose를 9D rotation + 3D position으로 출력할지, axis-angle + position으로 출력할지가 그대로 학습 안정성에 직결.
- **diffusion policy의 SE(3) trajectory**: noise를 SE(3) tangent에서 더할 것인지 vector에서 더할 것인지가 “distribution이 manifold 위에 잘 정의되는지”를 결정.
- **imitation의 action chunking**: chunk가 “joint angle 차이”인지 “end-effector pose 차이”인지에 따라 자연스러운 manifold가 달라진다.

이번 주에는 “이런 문제들이 어디서 오는지”의 출처만 표시해 두고, 구체적 해법은 Week 4 (so(3) exp/log), Week 6 (twist) 이후로 미룬다.

## 12. 연습문제와 상세 풀이

### 문제 1. 3R spatial arm의 C-space

3R spatial arm (관절 3개가 모두 회전관절)의 configuration space의 topology와 자유도를 적어라. 표현 차원과 비교해라.

**풀이.**
각 관절 \(\theta_i \in S^1\)이므로 \(\mathcal{C} = S^1 \times S^1 \times S^1 = T^3\). 자유도 3. 표현으로는 \((\theta_1, \theta_2, \theta_3) \in \mathbb{R}^3\)을 흔히 쓰지만, 이 표현은 \(\theta_i\)와 \(\theta_i + 2\pi\)를 다른 점으로 본다는 점이 “표현 차원이 자유도와 같지만 그렇다고 \(\mathbb{R}^3\)인 건 아니다”의 예.

### 문제 2. Quad rotor의 base pose

쿼드로터의 base pose는 어떤 manifold 위에 있는가? 자유도와 표현 차원을 비교하라.

**풀이.**
\((R, p) \in SO(3) \times \mathbb{R}^3 \cong SE(3)\). 자유도 6. quaternion + position 표현이면 \(4 + 3 = 7\)차원 표현. rotation matrix + position이면 \(9 + 3 = 12\)차원 표현. 어느 쪽이든 자유도보다 표현이 더 많다.

### 문제 3. 거리 함수

\(S^1\) 위의 두 점 \(\theta_1 = 0.1\)과 \(\theta_2 = 6.18\) 사이의 “자연스러운” 거리를 계산하라. \(\mathbb{R}\) 위에서 잰 거리와 비교하라.

**풀이.**
\(2\pi \approx 6.283\). \(\theta_2 - \theta_1 = 6.08\). 그런데 wrap-around까지 가면 \(2\pi - 6.08 \approx 0.20\)이 더 짧다. 따라서 \(S^1\) 위의 거리(가장 짧은 호의 길이)는 \(\min(6.08, 0.20) \approx 0.20\). \(\mathbb{R}\)로 보면 \(6.08\). 한쪽은 “거의 같은 자세”라고 말하고, 다른 쪽은 “먼 자세”라고 말한다. 이게 학습/평균/평활화에서 manifold를 무시했을 때 생기는 전형적 사고.

### 문제 4. C-space obstacle

평면 2R arm에 obstacle이 있어서, joint 2가 \(\pi/2 < \theta_2 < \pi\)이면 충돌이 발생한다고 가정. \(\mathcal{C}_{\text{free}}\)의 모양을 적어라.

**풀이.**
\(\mathcal{C} = T^2\)에서 \(\theta_2 \in (\pi/2, \pi)\)인 “띠”를 제거한 영역. 토러스에 한 줄로 띠를 그어 뽑은 형태. 평면 \(\mathbb{R}^2\)에서 사각형 일부를 제거한 모양과 위상이 다르다 — torus 위라 “위 끝과 아래 끝이 같으므로” 띠가 닫힌 고리가 된다.

### 문제 5. unicycle의 “할 수 있는 운동” 차원

unicycle의 instant motion이 만드는 vector space의 차원과, configuration space의 차원을 비교하라.

**풀이.**
configuration: \((x, y, \theta) \in SE(2)\), 차원 3. instant control: forward velocity \(v\), angular velocity \(\omega\), 두 개. 따라서 instant motion은 2차원 subspace를 만든다. 차원 차이 \(3 - 2 = 1\)이 “지금 당장은 직접 못 가는 방향” = 옆 방향. 그러나 \(v\)와 \(\omega\)를 적당히 조합하면 결국 옆으로 갈 수 있다 (평행주차). 이 “직접 입력은 못 하지만 도달 가능”이 Lie bracket 이야기로 이어진다 (Week 7 sidebar).

## 13. 다음 주와의 연결

이번 주는 “configuration space는 manifold다”라는 직관까지였다. 다음 주(Week 2)는 그 “manifold”라는 단어를 수학적으로 정확히 정의한다.

- chart, atlas, smooth structure.
- 같은 manifold 위에 두 chart가 있고, 둘이 잘 연결되어 있다는 것의 의미.
- tangent vector — 즉 manifold 위의 한 점에서의 “속도 벡터”.

이 정의들이 Week 3에서 SO(3) 위의 “angular velocity”와 “rotation matrix를 미분하면 무엇이 나오는가”에 그대로 적용된다.

손으로 더 익혀두기:
1. 종이에 \(T^2\) (도넛)을 그리고, 그 위의 한 점에서 “접면”이 어떻게 생겼을지 상상해 보기.
2. \(S^2\) (구) 위의 한 점에서, 접평면이 ambient 3D space의 \(\mathbb{R}^2\)임을 그림으로 확인.
3. SO(3)의 한 점 (예: identity \(I\))에서 접공간이 어떤 형태일지 추측해 보기 — Week 3의 출발점.
