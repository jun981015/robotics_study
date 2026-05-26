# TODO — 사람이 보완할 부분

이 노트는 12주 스터디의 **초안**이다. 아래 항목은 자동 생성으로는 메우기 어려운 부분이라, 스터디 운영 중에 사람이 직접 채워야 한다.

---

## 1. 수식·예제 검증

- [ ] 모든 손계산 예제(섹션 6)의 수치 다시 확인. 특히:
  - Week 4: z축 회전 exp/log 예제
  - Week 8: 2R / 3R planar arm PoE FK
  - Week 9: 위 arm의 Space/Body Jacobian
  - Week 12: two-pose graph residual 수치 예제
- [ ] Modern Robotics와 Barfoot의 부호·인덱스 convention이 충돌하는 부분을 본문에서 한 번 더 명시.
- [ ] adjoint 행렬 \(\mathrm{Ad}_T = \begin{bmatrix}R & 0 \\ [p]R & R\end{bmatrix}\)인지 \(\begin{bmatrix}R & [p]R \\ 0 & R\end{bmatrix}\)인지 — twist를 \([\omega, v]\) 또는 \([v, \omega]\) 중 어느 순서로 쓰는지에 따라 달라진다. 본 노트는 MR convention(\([\omega, v]\), \(\mathrm{Ad}_T = \begin{bmatrix}R & 0 \\ [p]R & R\end{bmatrix}\))으로 통일했으나, Barfoot 인용 시 변환되는지 다시 점검.

## 2. 그림

이 노트는 텍스트 중심이라 그림이 거의 없다. 적어도 다음 그림은 스터디 발표 자료에 추가하면 좋다.

- [ ] Week 1: 2-link arm의 \(T^2\) configuration space 시각화 (도넛)
- [ ] Week 2: chart 두 개가 겹치는 그림 (transition map)
- [ ] Week 3: SO(3) 위의 곡선 \(R(t)\)과 identity에서의 tangent space
- [ ] Week 6: screw axis 그림 (축, pitch, 회전+병진)
- [ ] Week 7: same physical perturbation을 space frame과 body frame에서 본 그림
- [ ] Week 8: PoE의 “관절을 펼치는” 순서를 보여주는 도식
- [ ] Week 9: Jacobian column이 각 screw에 대응하는 그림
- [ ] Week 10: SE(3) 위의 Newton step (retraction의 그림)
- [ ] Week 12: pose graph의 노드와 edge 그림

## 3. 코드 부록 (선택)

스터디 호흡에 따라, 매주 다음 형태의 numpy / pytorch mini code를 노트 부록으로 붙이면 좋다.

- [ ] Week 3, 4: skew, vee, exp, log of SO(3)
- [ ] Week 5, 6: SE(3) inverse, composition, hat / vee for se(3)
- [ ] Week 7: Adjoint 행렬, BCH 1차 근사
- [ ] Week 8: PoE FK 함수
- [ ] Week 9: Space / Body Jacobian via column-wise adjoint
- [ ] Week 10: SE(3) IK (damped least-squares)
- [ ] Week 12: 2-pose, 3-pose graph optimization 토이 코드

PyPose, jaxlie, manif 같은 기존 라이브러리는 “있다”라고 언급만 하고, **구현 자체는 처음에 직접 짜는 것을 권장**. 라이브러리로 가려진 추상화를 한 번은 손으로 풀어봐야 감이 잡힌다.

## 4. 보강해야 할 설명

- [ ] Week 7 BCH 절: 1차, 2차 근사를 더 친절하게.
- [ ] Week 10 manifold 위 Gauss-Newton 절: retraction과 lifted residual의 그림이 절실.
- [ ] Week 11 mass matrix-as-Riemannian-metric 절: 단순 비유 이상으로 “geodesic = inertial trajectory” 정도까지 한 줄 더 보강.
- [ ] Week 12 covariance frame change: \(\Sigma' = \mathrm{Ad}_T \Sigma \mathrm{Ad}_T^T\)의 부호·전치 점검.

## 5. 연습문제 난이도 균형

- [ ] 현재는 “계산 + 해석” 형태. 학생 수준에 따라 너무 쉽거나 너무 어려울 수 있음.
- [ ] 매주 “★ (정의 확인)”, “★★ (손계산)”, “★★★ (개념 이어가기)”의 3단계 표기 도입 검토.

## 6. 평가 / 운영

- [ ] 발표자 로테이션 표 (12주 × 2명) 작성.
- [ ] 출석/제출 관리 방법 결정.
- [ ] 최종 발표 또는 wrap-up 세미나 형식 확정.

## 7. tex 빌드 점검

- [ ] `tex/main.tex`가 `pdflatex` 또는 `xelatex`에서 빌드되는지 실제로 확인.
- [ ] 한국어 폰트 설정 (xelatex + `kotex` 또는 `xeCJK`).
- [ ] 수식 macro 통일 (e.g. `\so`, `\se`, `\SO`, `\SE`, `\hat`, `\vee`).
- [ ] 그림 자리 (`\includegraphics`)는 위 “그림” 섹션이 채워지면 같이 넣기.

## 8. 노트 ↔ tex 일치 검증

현재 `notes/week_NN.md`와 `tex/week_NN.tex`는 같은 내용을 다른 형식으로 적은 것이다. 한쪽을 수정하면 다른 쪽도 같이 고쳐야 한다.

- [ ] 학기 끝나는 시점에서 두 버전 diff 한 번 더 점검.
- [ ] 자동 변환 스크립트(`md → tex`)를 만들지 여부 결정.

## 9. 후속 스터디 아이디어 (12주 이후)

이 노트는 12주에서 끝나지만, 이어갈 수 있는 자연스러운 follow-up:

- Bundle Adjustment / Factor Graph (Dellaert, Kaess) 한 학기.
- Geometric Control on Lie Groups (Bullo–Lewis, Bloch).
- Differentiable Lie group programming for robot learning (DDP / iLQR on SE(3), differentiable rendering with SE(3)).
- VLA / diffusion policy의 SE(3) action head 설계 case study.

---

요약: **검증 (수식, 부호) + 그림 + 코드 + 운영 표 + tex 빌드** 다섯 축이 사람의 손을 기다린다.
