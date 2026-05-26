# 12주 Syllabus — Lie Groups for Robotics

## 전체 흐름

```
[기초 감각]            [SO(3)/SE(3) 본체]         [응용]
Week 1, 2     →    Week 3, 4, 5, 6, 7     →    Week 8, 9, 10, 11, 12
```

- **Week 1–2**: “로봇 pose는 \(\mathbb{R}^n\)이 아니다” 라는 감각.
  Configuration space, manifold, chart, tangent space.
- **Week 3–7**: SO(3), so(3), SE(3), se(3), adjoint.
  Lie group의 본체.
- **Week 8–12**: PoE, Jacobian, IK, dynamics/control, state estimation.
  실제 로봇 계산.

---

## 주차별 표

| Week | 주제 | 핵심 질문 | 주요 참고 |
|------|------|-----------|-----------|
| 1 | Configuration Space와 Manifold 감각 | 로봇 pose는 왜 \(\mathbb{R}^n\)이 아닌가? | MR Ch.2 |
| 2 | Smooth Manifold, Chart, Tangent Space | 좌표와 기하적 대상은 어떻게 구분하는가? | Lee Ch.1, 3 (필요한 만큼) |
| 3 | SO(3): Rotation Matrix와 Angular Velocity | rotation을 미분하면 무엇이 나오는가? | MR Ch.3.2.1, Barfoot Ch.6.2 |
| 4 | so(3), Hat/Vee, Exp/Log | Rodrigues formula는 왜 행렬 지수인가? | MR Ch.3.2.3, Barfoot Ch.7.1 |
| 5 | SE(3): Homogeneous Transform과 Pose Composition | pose 곱셈은 왜 group operation인가? | MR Ch.3.3 |
| 6 | se(3), Twist, Screw Motion | 강체 운동은 왜 항상 screw로 표현되는가? | MR Ch.3.3.2, 3.3.3 |
| 7 | Adjoint, BCH, Perturbation Propagation | frame이 바뀌면 좌표가 어떻게 바뀌는가? | Barfoot Ch.7.1.6, 7.2 |
| 8 | Product of Exponentials Formula | FK는 왜 \(e^{[S_1]\theta_1}\cdots M\) 형태인가? | MR Ch.4 |
| 9 | Space/Body Jacobian과 Velocity Kinematics | Jacobian은 단순 미분표인가, 다른 것인가? | MR Ch.5 |
| 10 | Inverse Kinematics와 Optimization on SE(3) | manifold 위에서 어떻게 minimize 하는가? | MR Ch.6, Barfoot Ch.8 |
| 11 | Wrench, Dynamics, Task-Space Control | mass matrix는 어떤 의미의 “matrix”인가? | MR Ch.8, 11 |
| 12 | State Estimation and Pose Graph on Lie Groups | pose error를 어떻게 정의하고 propagate 하는가? | Barfoot Ch.8, 9 |

---

## 매주 산출물

각 주차마다 다음 항목이 산출물로 남는다.

| 항목 | 형식 | 비고 |
|---|---|---|
| 노트 | `notes/week_NN.md` | 13개 섹션 |
| 정리본 | `tex/week_NN.tex` | PDF용 |
| 손계산 | 개인 노트 | 발표자가 칠판에 |
| 연습문제 풀이 | 제출 | 다음 주 전까지 |

---

## 누적 학습 결과

12주가 끝나면 다음을 “손으로” 할 수 있어야 한다.

1. 임의의 \(R \in SO(3)\)에 대해 axis-angle (log map) 계산.
2. 두 pose \(T_1, T_2\)의 error를 \(\log(T_1^{-1}T_2)^\vee \in \mathbb{R}^6\)로 계산.
3. 임의의 manipulator screw \(\{S_i\}\)에 대해 PoE FK 계산.
4. 위 FK의 space / body Jacobian 계산.
5. Damped least-squares IK 한 step.
6. SE(3) 위의 Gauss-Newton step (linearization at current iterate, update via exp).
7. Two-pose pose graph residual과 그 Jacobian (adjoint 포함).
8. Adjoint \(\mathrm{Ad}_T\)을 사용해 space twist ↔ body twist 변환.
9. mass matrix \(M(q)\)를 보고 “Riemannian metric으로 해석한다”는 말이 무슨 뜻인지 설명.
10. nonholonomic 자동차가 왜 옆으로 못 가지만 평행주차는 되는지 Lie bracket 직관으로 설명.

---

## Week 간 연결성 메모

- Week 1의 “자유도 vs 표현 차원” 감각이 → Week 3의 “rotation matrix는 9개 숫자지만 자유도는 3”과 같은 사실로 발전.
- Week 2의 tangent space 정의가 → Week 3, 4의 \(\mathfrak{so}(3)\), Week 6의 \(\mathfrak{se}(3)\)로 실체화.
- Week 4의 exp/log가 → Week 8 PoE의 building block.
- Week 5, 6의 SE(3) / twist가 → Week 9 Jacobian, Week 11 wrench/dynamics, Week 12 state estimation의 공통 언어.
- Week 7의 adjoint가 → Week 9의 space ↔ body Jacobian 변환, Week 12의 covariance frame change에 그대로 사용.
- Week 10의 manifold 위 optimization이 → Week 12 pose graph optimization으로 일반화.

Lie bracket / vector field / distribution은 Week 7에서 sidebar 형태로 한 번 등장하고, Week 11 dynamics에서 Coriolis와 함께, Week 12 nonholonomic 절에서 한 번 더 언급된다. 스터디 필수 학습 대상은 아니다.

---

## 운영 캘린더 예시 (방학 12주 가정)

| Week | 발표자 (예) | 미니 과제 |
|---|---|---|
| 1 | A | C-space 5개 사례에 대해 자유도와 manifold 종류 적기 |
| 2 | B | 2-sphere에 stereographic chart 직접 적기 |
| 3 | C | \(R(t)R(t)^T=I\) 미분, skew-symmetric 유도 |
| 4 | D | z축 30도 회전의 axis-angle 직접 계산 |
| 5 | A | 두 SE(3) pose 합성 손계산 |
| 6 | B | 주어진 twist의 screw axis 추출 |
| 7 | C | space twist ↔ body twist 변환 손계산 |
| 8 | D | 2R planar arm PoE FK 계산 |
| 9 | A | 위 arm의 space/body Jacobian 계산 |
| 10 | B | IK 한 step (damped least-squares) 손으로 |
| 11 | C | 2R arm의 \(\tau = J^T F\) 검증 |
| 12 | D | two-pose graph residual & 그 Jacobian 손계산 |

---

자세한 주차별 내용은 `notes/week_NN.md` 참고.
