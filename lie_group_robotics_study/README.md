# Lie Groups for Robotics: From Rigid-Body Motion to Estimation and Control
## 로보틱스를 위한 Lie Group: 강체 운동, 기구학, 제어, 상태추정까지

대학원 로봇러닝 / 강화학습 연구실의 방학 스터디 노트.
12주 동안 Lie group이 로보틱스에서 어떻게 쓰이는지 깊게 본다.

---

## 1. 이 스터디의 철학

이 스터디는 **순수 수학 세미나가 아니다.**
하지만 동시에 “SE(3) 코드 어떻게 쓰는지 보여주는 튜토리얼”도 아니다.

목표는 하나다.

> **로봇에서 자연스럽게 튀어나오는 계산 문제를 따라가다 보면, 알고 보니 그게 Lie group / smooth manifold / Riemannian geometry라는 수학 언어로 깔끔하게 정리된다는 사실을 체득한다.**

따라서 설명 순서는 항상 다음과 같다.

1. **로봇에서 이런 계산을 해야 한다.**
   예: 두 pose의 차이, end-effector 속도 제어, IK error.
2. **그런데 단순히 빼거나 더하면 이상해진다.**
   예: rotation matrix를 그냥 빼면 SO(3) 위에 안 남는다.
3. **수학에서는 이걸 이렇게 부른다.**
   예: log map, tangent space, Lie algebra, Jacobian rank drop.
4. **이 수학 언어를 쓰면 로봇 계산이 어떤 식으로 깨끗해지는가.**
   예: pose error는 \(\log(T_1^{-1}T_2)^\vee\), Jacobian은 differential의 좌표 표현.

수학 → 로봇이 아니라, **로봇 → 수학**이다.

---

## 2. 누가 읽으면 좋은가

- 로봇러닝 / 강화학습 / 매니퓰레이션 / 모바일 로봇 연구실 대학원생
- 선형대수, 미적분, 확률은 익숙하지만 **미분기하/리군**은 처음인 사람
- 로봇 코드(URDF, FK, IK, MPC, SLAM)는 다뤄봤지만 그 안의 SE(3) 계산이 “왜 그렇게 생겼는지” 답답한 사람
- VLA, diffusion policy, imitation learning에서 action을 어떻게 표현할지 고민하는 사람

수학과 학부 수준의 미분기하를 끝낸 사람에게는 이 노트가 다소 친절하게 느껴질 수 있다. 그건 의도된 친절함이다.

---

## 3. 핵심 관점

이 스터디 전체를 관통하는 한 줄.

> **로봇의 pose는 벡터 공간 위의 점이 아니다. 하지만 “순간 운동”과 “작은 변화”는 벡터처럼 다룰 수 있다.**

- pose는 \(SO(3), SE(3)\) 위에 산다. 이건 **Lie group**이자 **smooth manifold**.
- 순간 속도, 작은 오차, perturbation은 **tangent space / Lie algebra**에 산다. 여기는 벡터 공간.
- finite motion은 `exp` map으로 tangent → group으로 올린다.
- error는 `log` map으로 group → tangent로 내린다.
- 이 위에 PoE (Product of Exponentials), Jacobian, IK, MPC, pose graph optimization이 전부 올라간다.

---

## 4. 참고 자료의 역할

이 스터디는 3개의 자료를 중심으로 굴러간다. 각자 역할이 다르다.

| 자료 | 역할 | 사용 비중 |
|---|---|---|
| [**Modern Robotics**](https://hades.mech.northwestern.edu/images/7/7f/MR.pdf) (Lynch & Park) | 메인 교과서. 로보틱스 흐름 (config space → SO(3) → SE(3) → PoE → Jacobian → dynamics → control) 자체가 이 책의 구성 | 높음 |
| [**State Estimation for Robotics**](https://asrl.utias.utoronto.ca/~tdb/bib/barfoot_ser24.pdf) (Barfoot) | adjoint, BCH, perturbation, covariance, pose graph 등 “추정 관점”의 Lie group | 중간 ~ 높음 (특히 Week 7, 12) |
| [**Introduction to Smooth Manifolds**](https://sites.math.washington.edu/~lee/Books/ISM/) (Lee) | 수학적 백업. chart, tangent vector, vector field, Lie group 정의를 “정식으로” 확인하고 싶을 때만 | 낮음 (수학 사전) |

**중요**: Lee를 메인으로 끌고 오지 않는다. Lee는 “수학적으로 정확히 말하면 이건 X다”가 필요할 때만 펼친다.

---

## 5. 12주 로드맵 요약

자세한 표는 `syllabus_12week.md` 참고.

| Week | 주제 | 핵심 한 줄 |
|---|---|---|
| 1 | Configuration Space와 Manifold 감각 | 로봇 pose는 \(\mathbb{R}^n\)이 아니다 |
| 2 | Smooth Manifold, Chart, Tangent Space | 좌표 표현 ≠ 기하적 대상 |
| 3 | SO(3): Rotation Matrix와 Angular Velocity | \(\dot RR^T \in \mathfrak{so}(3)\) |
| 4 | so(3), Hat/Vee, Exp/Log | Rodrigues formula는 행렬 지수 |
| 5 | SE(3): Homogeneous Transform | pose 곱셈은 group operation |
| 6 | se(3), Twist, Screw Motion | 모든 강체 운동은 screw |
| 7 | Adjoint, BCH, Perturbation | frame이 바뀌면 좌표가 바뀐다 |
| 8 | Product of Exponentials Formula | FK = \(e^{[S_1]\theta_1}\cdots M\) |
| 9 | Space/Body Jacobian | \(V = J(\theta)\dot\theta\) |
| 10 | IK and Optimization on SE(3) | manifold 위의 Gauss-Newton |
| 11 | Wrench, Dynamics, Task-Space Control | \(\tau = J^T F\), mass matrix는 Riemannian metric |
| 12 | State Estimation, Pose Graph on Lie Groups | \(\log(Z_{ij}^{-1}T_i^{-1}T_j)^\vee\)을 최소화 |

---

## 6. 매주 노트 구조

각 `notes/week_NN.md`는 동일한 13개 섹션을 따른다.

1. 학습 목표
2. Why this matters (로보틱스 관점)
3. 읽을 범위 (MR / Barfoot / Lee 어느 챕터)
4. 핵심 정의
5. 핵심 공식
6. 손계산 예제
7. 구조적 해석 (좌표 vs 기하)
8. 로보틱스 응용
9. 수학적 위치: 로봇 ↔ 수학 매핑 표
10. 미분기하 / 리만기하 연결
11. 로봇러닝 연구 연결
12. 연습문제와 상세 풀이
13. 다음 주와의 연결

이 구조는 매주 동일하게 유지된다. 그래야 “이번 주에는 어디까지가 정의, 어디서부터가 응용인지”를 매번 다시 헤매지 않는다.

---

## 7. 운영 방법 제안

스터디는 12주, 매주 1.5~2시간을 가정한다.

- **사전 학습 (개인, 60~90분)**: 주차 노트의 1~9번 섹션을 읽고 손계산 예제(섹션 6)을 직접 풀어본다.
- **세미나 (대면, 60~90분)**:
  - 발표자 1: 정의와 공식 (섹션 4, 5)
  - 발표자 2: 손계산 예제 1개 칠판 풀이 (섹션 6)
  - 전원: 연습문제 1개 같이 풀기 (섹션 12)
  - 토론: “이 주차 개념이 내 연구에 어떻게 들어올 수 있는가?” (섹션 11)
- **사후**: 연습문제 나머지를 각자 풀이 제출, 또는 미니 코드 (numpy로 SE(3) 연산 구현)로 대체.

핵심은 **칠판에서 손으로 계산해본 사람이 매주 한 명은 나와야 한다는 것.** SE(3)는 손에 안 익히면 그냥 “라이브러리 호출”로 끝나버린다.

---

## 8. 파일 구조

```
lie_group_robotics_study/
├── README.md                  # 이 파일
├── syllabus_12week.md         # 12주 로드맵 표
├── references.md              # 4개 자료의 역할 정리
├── TODO.md                    # 사람이 보완해야 할 부분
├── notes/                     # Markdown 노트
│   ├── week_01.md ~ week_12.md
└── tex/                       # LaTeX 버전 (출판/배포용)
    ├── main.tex
    └── week_01.tex ~ week_12.tex
```

`notes/`는 평소 스터디에서 쓰는 작업본, `tex/`는 학기 끝에 PDF로 묶을 때 쓰는 정리본이다. 두 버전은 내용상 일치하지만 표현은 약간 다르다 — 노트는 markdown의 표 / inline math 위주, tex는 수식 환경과 정리 환경 위주.

---

## 9. 작성에 대한 디스클레이머

이 노트는 **스터디 초안**이다.

- 수식이나 인덱스 컨벤션은 Modern Robotics를 기본으로 따른다. Barfoot은 column-vector / left-perturbation 컨벤션을 종종 다르게 쓰는데, 그 부분은 본문에서 명시한다.
- 예제 수치는 손으로 다시 한 번 확인하는 것을 권장한다.
- “수학적으로 더 엄밀한 정의”가 필요하면 Lee를 직접 찾아 보충하라. 이 노트는 그걸 다 적어주지 않는다.
- 모든 한국어 표현은 가능한 한 수학적/공학적 표준 용어를 따랐지만, 직역이 자연스럽지 않은 경우 영어 용어를 그대로 쓴다 (예: twist, wrench, adjoint).

자세한 “아직 보완이 필요한 항목”은 `TODO.md` 참고.
