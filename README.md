# Aggressive-Maneuver-Stabilization-for-a-Minidrone

# Robust Drone Attitude Stabilization Under External Torque Disturbances

쿼터니언 기반 자세 제어기를 활용한 미니드론의 공격적 기동 복구 및 외부 토크 교란 강건성 연구

## Overview

본 프로젝트는 Parrot Mambo 미니드론 시뮬레이션 환경에서 **급격한 자세 변화(flip) 후 안정적 복구**와 **외부 토크 교란에 대한 강건한 자세 유지**를 목표로 한다. MathWorks의 Simulink Support Package for Parrot Minidrones를 기반으로 하며, 기존 오일러 각도 기반 제어기를 쿼터니언 기반 비선형 제어기로 교체하여 짐벌 락(Gimbal Lock) 없이 전 자세 영역에서의 안정적 제어를 달성한다.

**데모 영상:** https://youtu.be/S1a9L4clW38

## Background

### 문제 정의

드론이 외부 충격이나 돌풍에 의해 급격히 기울어지거나 뒤집어졌을 때, 신속하게 안정 자세로 복귀하는 것은 실내 협소 공간, 배달, 탐사 등 실용적 드론 운용에 핵심적인 과제이다. 이 문제는 다음 두 가지 기술적 난관을 포함한다.

**자세 표현의 특이점 문제:** 전통적인 오일러 각도(Roll, Pitch, Yaw) 표현은 Pitch가 ±90°에 근접하면 짐벌 락이 발생하여 한 자유도를 잃는다. 드론이 뒤집히는 상황에서는 이 특이점을 반드시 통과하므로, 오일러 각도 기반 제어기로는 플립 복구가 불가능하다.

**외부 교란에 대한 강건성:** 단순히 플립 복구에 성공하는 것을 넘어, 지속적인 외력(바람, 충격) 하에서도 안정 자세를 유지하려면 제어기의 토크 여유(torque margin)와 교란 방향별 강건성을 정량적으로 검증해야 한다.

### 자세 표현 방식 비교

| 표현 방식 | 파라미터 수 | 짐벌 락 | Unwinding | 비고 |
|---------|----------|--------|-----------|-----|
| 오일러 각도 | 3 | 있음 | 해당 없음 | 직관적이지만 ±90° 특이점 |
| 쿼터니언 | 4 | 없음 | 발생 가능 | ±q가 동일 자세를 표현 |
| 회전 행렬 | 9 | 없음 | 없음 | 연산량 많음, Unwinding 없음 |

본 프로젝트에서는 **쿼터니언**을 자세 표현으로 채택한다. 4개의 파라미터만으로 특이점 없는 제어가 가능하며, 삼각함수 없이 사칙연산으로 회전 연산을 수행할 수 있어 저사양 하드웨어에서도 실시간 구현이 가능하다.

## Theoretical Foundation

### 쿼터니언 기반 드론 역학 모델

드론의 상태를 쿼터니언 q = (η, ε) ∈ S³와 각속도 ω ∈ ℝ³로 표현하며, 운동 방정식은 다음과 같다.

**쿼터니언 운동학:**
```
q̇ = ½ q ⊗ ν(ω)
```

**회전 동역학 (외부 토크 포함):**
```
Jω̇ = −ω × (J·ω) + τ_control + τ_ext
```

여기서 J는 관성 텐서, τ_control은 제어 토크, τ_ext는 외부 교란 토크이다.

### 제어기 설계: P² 쿼터니언 제어기

Fresk & Nikolakopoulos (2013)의 비선형 P² 제어기를 기반으로 한다.

**오차 쿼터니언 계산:**
```
q_err = q_ref ⊗ q_m*
```

**제어 법칙:**
```
τ = −Pq · [q_err₁, q_err₂, q_err₃]ᵀ − Pω · [ωx, ωy, ωz]ᵀ
```

- Pq: 자세 오차 게인 (외부 루프) — 목표 자세로 복귀하는 복원력
- Pω: 각속도 게인 (내부 루프) — 회전 속도를 억제하는 댐핑력
- q₀ < 0일 경우 최단 경로 회전 방향으로 자동 전환

### 상태 추정: 쿼터니언 상보 필터

Faessler et al. (2015)의 방법에 기반한 쿼터니언 상보 필터로 센서 융합을 수행한다.

- 자이로스코프: 쿼터니언 적분으로 단기 자세 변화 추적 (고주파 신뢰)
- 가속도계: 중력 방향으로부터 절대 기울기 보정 (저주파 신뢰)
- 기압계 + IMU: 고도 추정 (플립 중 초음파 센서 비신뢰 문제 회피)

### 게인 스케줄링

정상 비행 모드와 곡예(aerobatic) 모드를 전환하는 게인 스케줄링 전략을 적용한다.

- **정상 모드:** 위치 + 자세 6-DOF 제어 (PID × 6개)
- **곡예 모드:** 자세만 제어 (위치 제어 비활성화, 공격적 게인)
- **전환 조건:** 시간 기반 (t=10s에 플립 시작) 또는 자세 오차 기반

### 참고 논문

| 논문 | 핵심 기여 | 본 프로젝트 활용 |
|------|---------|-------------|
| Fresk & Nikolakopoulos (2013) | 순수 쿼터니언 P² 제어기 | 기본 자세 제어 알고리즘 |
| Chen & Pérez-Arancibia (2016) | 19g 쿼드로터 다중 플립 | 게인 스케줄링 전략 |
| Oliva-Palomo et al. (2018) | 비선형 타원체 자세 제어 | 비선형 포화 항 설계 |
| Faessler et al. (2015) | 비전 기반 쿼드로터 복구 | 쿼터니언 상태 추정기 |
| Lee et al. (2010) | SE(3) 기하학적 추적 제어 | 이론적 비교 및 분석 |
| Mayhew et al. (2011) | 하이브리드 제어 Unwinding 방지 | Unwinding 문제 이해 및 향후 확장 |

## System Architecture

```
┌─────────────────────────────────────────────────────────┐
│                    Command Input                         │
│          (Hover reference / Flip trajectory)             │
└──────────────────────┬──────────────────────────────────┘
                       │
                       ▼
┌─────────────────────────────────────────────────────────┐
│              Flight Controller (Modified)                │
│  ┌──────────────────┐  ┌──────────────────────────────┐ │
│  │   Normal Mode    │  │     Aerobatic Mode           │ │
│  │  6-DOF PID       │◄─►  Quaternion attitude only    │ │
│  │  Position+Att    │  │  Aggressive gains            │ │
│  └──────────────────┘  └──────────────────────────────┘ │
└──────────────────────┬──────────────────────────────────┘
                       │ τ_control
                       ▼
┌─────────────────────────────────────────────────────────┐
│                Motor Mixing Algorithm                    │
│   [T, τ_φ, τ_θ, τ_ψ] → [M1, M2, M3, M4] speeds       │
└──────────────────────┬──────────────────────────────────┘
                       │
                       ▼
┌─────────────────────────────────────────────────────────┐
│        Nonlinear Plant Model (6-DOF Rigid Body)         │
│  Motor dynamics → Rigid body EOM → Environment          │
│                                  + τ_ext (disturbance)  │
└──────────────────────┬──────────────────────────────────┘
                       │ Sensor data
                       ▼
┌─────────────────────────────────────────────────────────┐
│         Quaternion State Estimator                       │
│  Complementary filter (Gyro + Accel + Baro fusion)      │
│  Output: estimated q, ω, altitude                       │
└──────────────────────┬──────────────────────────────────┘
                       │ Feedback
                       └──────────────► (back to Controller)
```

## Project Structure

```
project/
├── controller/              # Flight control system (core modified code)
│   ├── estimator/           # Quaternion-based state estimator
│   └── flightController/    # P² quaternion attitude controller
├── mainModels/              # Top-level Simulink models (.slx)
├── nonlinearAirframe/       # 6-DOF rigid body plant model
├── linearAirframe/          # Linearized model for initial tuning
├── libraries/               # Reusable Simulink block libraries
├── support/                 # Bus objects, parameter initialization
│   └── disturbance_params.m # External disturbance configuration
├── utilities/               # Helper functions and analysis scripts
├── tests/                   # Test scripts
├── work/                    # Working directory
└── parrotMinidroneHover.prj # MATLAB project entry point
```

## Phase 1: Flip Recovery (Completed)

기존 project-230 (ouafi98) 기반으로 구현 완료된 기능이다.

**구현 내용:**
- t=10s에 Roll축 기준 360° 플립 기동 실행
- 쿼터니언 기반 상태 추정기로 전 자세 영역에서 자세 추정
- 게인 스케줄링으로 정상/곡예 모드 자동 전환
- 플립 완료 후 안정적 호버링 복귀

**제어 파라미터:** Pq = 20, Pω = 4, 토크 제한 ±4 Nm

## Phase 2–6: External Torque Disturbance Experiments

### 실험 설계 원칙

**병진 외력(F_ext) 제외 근거:** 캐스케이드 제어 구조에서 병진 교란은 외부 루프(위치 제어기)가 흡수하며 자세 안정성에 직접적 위협이 아니다. 본 연구에서는 자세 역학에 직접 작용하는 **토크 교란(τ_ext)**에 집중한다.

**외부 토크가 치명적인 이유:** 토크 교란은 자세를 직접 틀어뜨려 추력 방향을 변화시키고, 이로 인해 중력 보상이 실패하여 추락으로 이어진다. 이는 제어기의 "목표를 따라가는 능력 자체"를 공격하는 것이다.

### 토크 교란 크기 기준

Parrot Mambo의 단일 축 최대 제어 토크 τ_max ≈ 0.004 Nm을 기준으로 교란 레벨을 정의한다.

| Level | τ_ext (Nm) | τ_max 대비 | 물리적 의미 |
|-------|-----------|----------|----------|
| 1 | 0.0005 | ~12.5% | 약한 실내 바람 |
| 2 | 0.001 | ~25% | 중간 돌풍 |
| 3 | 0.002 | ~50% | 강한 돌풍 |
| 4 | 0.004 | ~100% | 제어 능력 한계 |
| 5 | 0.006 | ~150% | 제어 불가 영역 탐색 |

### 토크 교란 좌표계

기체 좌표계에서 외부 토크 τ_ext = [τ_x, τ_y, τ_z]ᵀ의 각 성분은 다음과 같다.

- **τ_x (Roll):** 드론을 좌우로 기울임 — 횡방향 위치 이탈 유발, 위험도 높음
- **τ_y (Pitch):** 드론을 전후로 기울임 — 고도 및 종방향 위치 이탈 유발, 위험도 높음
- **τ_z (Yaw):** 드론을 수직축으로 회전 — 기울어지지 않아 위험도 낮음

다축 교란은 구면 좌표계로 파라미터화한다: τ_ext = τ_mag × [sin(θ)cos(φ), sin(θ)sin(φ), cos(θ)]

### Phase 2: Single-Axis Constant Torque

한 축에 일정 크기의 토크를 인가하여 기본 복원력을 확인한다.

**실험 매트릭스:** 3축 × 5 레벨 = 15개 실험

| ID | Axis | τ_ext (Nm) | Duration | Onset |
|----|------|-----------|----------|-------|
| 2-A1~A5 | Roll (x) | 0.0005 ~ 0.006 | 5s | t=5s |
| 2-B1~B5 | Pitch (y) | 0.0005 ~ 0.006 | 5s | t=5s |
| 2-C1~C5 | Yaw (z) | 0.0005 ~ 0.006 | 5s | t=5s |

### Phase 3: Multi-Axis Constant Torque

여러 축에 동시 교란을 인가하여 축간 결합(cross-coupling) 효과를 분석한다.

| ID | θ | φ | Description | τ_mag |
|----|---|---|-------------|-------|
| 3-A | π/2 | π/4 | Roll+Pitch 동시 (45°) | 0.002 |
| 3-B | π/4 | π/4 | Roll+Pitch+Yaw 동시 | 0.002 |
| 3-C | π/2 | sweep | 수평면 방향 스윕 (0~2π) | 0.002 |

### Phase 4: Time-Varying Disturbance

시간에 따라 변하는 교란으로 제어기의 동적 응답 특성을 분석한다.

**Sinusoidal:** τ_ext(t) = A·sin(2πft)·d, 주파수 f = 0.5~5 Hz 스윕으로 대역폭 한계 측정

**Step (반복):** 주기적 on/off로 과도 응답 반복 측정

**Impulse:** 10~50 ms 동안 큰 토크(0.01~0.02 Nm) 인가, 충격 후 복원 시간 측정

### Phase 5: Stochastic Disturbance

방향과 크기가 무작위로 변하는 현실적 교란 모델이다.

```
τ_ext(t) = σ · n(t),    n(t) ~ N(0, I₃),    σ = 0.0005 ~ 0.003 Nm
```

대역 제한 필터를 적용하여 물리적으로 현실적인 바람 모델로 구성한다.

### Phase 6: Combined Scenario

플립 기동과 외부 교란을 동시에 인가하는 최종 통합 테스트이다.

| ID | Description |
|----|-------------|
| 6-A | 플립 진행 중(t=10~10.5s) 상수 토크 인가 |
| 6-B | 플립 복구 직후(t=10.5~12s) 임펄스 교란 |
| 6-C | 호버링 + 확률적 교란 + 주기적 플립 |

## Evaluation Metrics

모든 실험에서 일관되게 측정하는 정량적 성능 지표는 다음과 같다.

| Metric | Definition | Unit |
|--------|-----------|------|
| Recovery Time (τ_s) | 교란 종료 후 자세 오차가 5% 이내로 정착하는 시간 | s |
| Max Deviation (θ_max) | 교란 중 최대 자세 이탈 각도, θ = 2·acos(\|η̄\|) | rad |
| Control Effort (E) | 누적 제어 에너지, E = ∫τᵀτ dt | Nm²·s |
| Stability Boundary (τ_crit) | 시스템이 발산하기 시작하는 임계 교란 크기 | Nm |
| Directional Robustness | (θ, φ) 방향별 τ_crit의 히트맵 | Nm |

## Getting Started

### Requirements

- MATLAB R2021a 이상
- Simulink
- Aerospace Blockset
- Simulink Support Package for Parrot Minidrones

### Installation & Run

```bash
git clone https://github.com/[your-username]/drone-stabilization.git
cd drone-stabilization
```

1. MATLAB에서 `parrotMinidroneHover.prj`를 더블클릭하여 프로젝트를 엶
2. `mainModels/` 폴더의 시뮬레이션 모델을 실행
3. 기본 설정: t=10s에 Roll축 플립 실행 후 안정 복귀

### Disturbance Configuration

`support/disturbance_params.m`에서 외부 교란 파라미터를 설정한다.

```matlab
dist.type      = 'constant';    % 'constant', 'sinusoidal', 'impulse', 'stochastic'
dist.magnitude = 0.002;          % Nm
dist.direction = [1; 0; 0];      % Unit vector (Roll direction)
dist.t_start   = 5;              % Disturbance onset time (s)
dist.t_end     = 10;             % Disturbance end time (s)
dist.frequency = 1;              % Hz (for sinusoidal type)
dist.noise_std = 0.001;          % Nm (for stochastic type)
```

## References

1. E. Fresk and G. Nikolakopoulos, "Full Quaternion Based Attitude Control for a Quadrotor," *European Control Conference (ECC)*, 2013.
2. Y. Chen and N. O. Pérez-Arancibia, "Generation and real-time implementation of high-speed controlled maneuvers using an autonomous 19-gram quadrotor," *IEEE ICRA*, 2016.
3. F. Oliva-Palomo et al., "Nonlinear ellipsoid based attitude control for aggressive trajectories in a quadrotor," *Control Engineering Practice*, vol. 77, 2018.
4. M. Faessler et al., "Automatic Re-Initialization and Failure Recovery for Aggressive Flight with a Monocular Vision-Based Quadrotor," *IEEE ICRA*, 2015.
5. T. Lee, M. Leok, and N. H. McClamroch, "Geometric Tracking Control of a Quadrotor UAV on SE(3)," *49th IEEE CDC*, 2010.
6. C. G. Mayhew, R. G. Sanfelice, and A. R. Teel, "Quaternion-Based Hybrid Control for Robust Global Attitude Tracking," *IEEE Trans. Automatic Control*, vol. 56, no. 11, 2011.

## Acknowledgments

본 프로젝트는 [ouafi98/project-230](https://github.com/ouafi98/project-230)의 코드를 기반으로 하며, MathWorks Excellence in Innovation Project #230의 프레임워크를 활용한다.

## License

MIT License
