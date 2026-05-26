# References — 자료별 역할 정리

이 스터디는 3개 자료를 중심으로 굴러간다. 각 자료가 다루는 범위와 강점이 다르기 때문에, “언제 어떤 자료를 펴야 하는가”를 미리 정리해 둔다.

---

## 1. Modern Robotics: Mechanics, Planning, and Control
**Lynch and Park, Cambridge University Press, 2017**

- 메인 교과서.
- 이 스터디의 전체 흐름 (configuration space → SO(3) → SE(3) → PoE → Jacobian → dynamics → control)이 사실상 이 책의 흐름을 따른다.
- 표기법(twist는 6D vector, screw는 \([\hat\omega, v]^T\), space/body 구분 등)도 이 책 기준.

| 챕터 | 어디 쓰이는가 |
|---|---|
| Ch.2 Configuration Space | Week 1 |
| Ch.3.1 Rigid-Body Motions Intro | Week 5 |
| Ch.3.2 Rotation and Angular Velocity | Week 3, 4 |
| Ch.3.3 Rigid-Body Motions and Twists | Week 5, 6 |
| Ch.3.4 Wrenches | Week 11 |
| Ch.4 Forward Kinematics (PoE) | Week 8 |
| Ch.5 Velocity Kinematics and Statics (Jacobian) | Week 9, 11 |
| Ch.6 Inverse Kinematics | Week 10 |
| Ch.8 Dynamics of Open Chains | Week 11 |
| Ch.11 Robot Control | Week 11 |
| Ch.13 Wheeled Mobile Robots | Week 7 sidebar (nonholonomic) |

**왜 메인인가**: 학부생도 따라갈 수 있는 톤이면서, screw / PoE / body twist 같은 “Lie 관점의 로보틱스”를 명시적으로 가르치는 거의 유일한 표준 교과서.

---

## 2. State Estimation for Robotics
**Timothy D. Barfoot, Cambridge University Press, 2017 (Ch.6, 7, 8, 9 중심)**

- 상태추정 관점의 보조 교과서.
- Modern Robotics가 “기구학·동역학·제어”라면, Barfoot은 “**위 모든 걸 noisy data 위에서 추정**”하는 책이다.
- adjoint, BCH, left/right perturbation, covariance propagation on Lie groups, pose graph optimization은 Barfoot에서 가져온다.

| 챕터 | 어디 쓰이는가 |
|---|---|
| Ch.6 3D Geometry | Week 3, 5 |
| Ch.7.1 Matrix Lie Groups (SO(3), SE(3) basics) | Week 3 ~ 6 |
| Ch.7.1.6 Adjoint | Week 7 |
| Ch.7.2 BCH and perturbation | Week 7 |
| Ch.7.3 Probability and Lie groups | Week 12 |
| Ch.8 Pose Estimation | Week 12 |
| Ch.9 Bundle Adjustment / SLAM | Week 12 |

**컨벤션 주의**: Barfoot은 chapter에 따라 좌측 perturbation \(T \leftarrow \exp(\xi^\wedge) T\)을 쓰기도 하고 우측 perturbation을 쓰기도 한다. 이 노트에서는 좌측이라고 명시하지 않는 한 우측 perturbation \(T \leftarrow T \exp(\xi^\wedge)\)로 통일한다. 다를 경우 본문에 명시.

---

## 3. Introduction to Smooth Manifolds
**John M. Lee, Springer, 2nd ed.**

- **수학 사전**.
- 메인으로 끌고 오지 않는다. “Modern Robotics가 ‘이건 manifold다’라고 한 줄 쓰고 넘어가는데 진짜 manifold가 뭔지 정확히 알고 싶다”라는 순간에만 펴라.

| 챕터 | 어디 쓰이는가 |
|---|---|
| Ch.1 Smooth Manifolds | Week 2 (chart, atlas) |
| Ch.2 Smooth Maps | Week 2, 9 |
| Ch.3 Tangent Vectors | Week 2, 3 |
| Ch.8 Vector Fields, Lie Bracket | Week 7 sidebar |
| Ch.7 Lie Groups (basic) | Week 3, 4 |
| Ch.13 Riemannian Metrics | Week 11 sidebar (mass matrix) |

**경계**: differential form, de Rham cohomology, Stokes 등은 이 스터디에서 다루지 않는다. Lee에서도 그 부분은 펴지 않는다.

---

## 보조 자료 (선택)

스터디 시간에 직접 다루지는 않지만, 더 깊이 보고 싶을 때 추천하는 자료들. 이 노트에서는 인용하지 않으며, “더 읽고 싶으면 이런 게 있다”의 목적이다.

- **A Mathematical Introduction to Robotic Manipulation** (Murray, Li, Sastry, 1994) — Modern Robotics보다 오래된 screw-theoretic 교재. PoE의 historical reference.
- **A Micro Lie Theory for State Estimation in Robotics** (Solà, Deray, Atchuthan, 2018) — Lie 추정의 짧은 모노그래프. Barfoot Ch.7의 압축판.
- **Geometric Control of Mechanical Systems** (Bullo, Lewis) — Riemannian metric과 mechanical control system을 깊게 다룸. Week 11 backup.
- **Stochastic Models, Information Theory, and Lie Groups** (Chirikjian) — Lie group 위의 확률. Week 12 보강용.
- **State Estimation for Robotic Manipulation** 강의노트, lecture series (Kobilarov, Falanga 등) — 짧고 빠르게 핵심만 보고 싶을 때.

---

## 인용 컨벤션

본문 안에서는 `(MR §3.2.1)`, `(Barfoot §7.1.6)`, `(Lee §3)` 처럼 짧게 표시한다. 특정 정의나 공식을 그대로 쓸 때만 쪽수까지 적는다.

직접 인용은 최대한 피하고, 내용을 이해해서 자체적으로 재구성한다 — 이 노트가 “요약 정리집”이 되지 않기 위해서.
