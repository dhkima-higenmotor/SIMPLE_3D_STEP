# SIMPLE 3D STEP 이론 문서

> **Language:** [English (theory.md)](theory.md) | **한국어**

이 문서는 [README_KO.md](../README_KO.md)의 **주요 특징** 절을 수학·알고리즘 배경까지
확장한 것입니다. 여기서 인용한 모든 임계값과 가중치, 수식은 `src/simple_3d_step/core/`
구현이 실제로 사용하는 값이므로, 이론과 코드를 함께 읽을 수 있도록 구성했습니다.

**목차**

1. [문제 정의와 파이프라인](#1-문제-정의와-파이프라인)
2. [STEP 어셈블리 파싱 (XCAF)](#2-step-어셈블리-파싱-xcaf)
3. [2-Pass 외관 가시성 분석](#3-2-pass-외관-가시성-분석)
4. [정밀 B-Rep 솔리드화](#4-정밀-b-rep-솔리드화)
5. [크로스 커널 STEP 정규화](#5-크로스-커널-step-정규화)
6. [프리징 없는 GUI 및 멀티코어 아키텍처](#6-프리징-없는-gui-및-멀티코어-아키텍처)
7. [복잡도와 파라미터 가이드](#7-복잡도와-파라미터-가이드)
8. [가정과 한계](#8-가정과-한계)
9. [참고문헌](#9-참고문헌)

---

## 1. 문제 정의와 파이프라인

$N$ 개의 솔리드(하우징, 커버, 로터, 기어, 베어링, PCB, 체결부품)로 이루어진
어셈블리 $\Omega=\bigcup_{i=1}^{N}\Omega_i$ 가 주어졌을 때, 목표는 다음을 만족하는
단일 폐합 솔리드 $\Omega^{\ast}$ 를 만드는 것입니다.

```math
\partial\Omega^{\ast} \cap \partial\Omega_{\text{ext}} \;\approx\; \partial\Omega_{\text{ext}},
\qquad
\mathrm{interior}(\Omega^{\ast}) \;\supset\; \mathrm{interior}(\Omega),
```

여기서 $\Omega_{\text{ext}}$ 는 *외부에서 보이는* 부품들의 합집합이고,
$\mathrm{interior}$ 는 둘러싸인 재료 부피를 뜻합니다. 즉 **외관 B-Rep 곡면은
원본 그대로 유지하고, 숨은 내부 부품은 제거하며, 둘러싸인 내부는 채워서 단면 절단
시 속이 꽉 찬 재료로 보이게 한다**는 것입니다.

구현은 다음과 같은 결정론적 단계로 진행됩니다.

```mermaid
flowchart TB
    subgraph S1["1. 입력 및 가시성 광선 분석"]
        direction LR
        A["STEP 파일"] --> B["XCAF 파싱<br/>리프 솔리드"]
        B --> C["테셀레이션<br/>부품/면 매핑"]
        C --> D["Pass 1<br/>외부→내부 광선"]
        D --> E["Pass 2<br/>내부→외부 탈출 검사"]
    end

    subgraph S2["2. 분류 및 정밀 솔리드화"]
        direction LR
        F["분류<br/>Keep / Drop"] --> G["유지 솔리드 힐링"]
        G --> H["해석적 내부 코어"]
        H --> I["2계층 정밀 Fuse"]
        I --> J["공동 껍질 소거"]
    end

    subgraph S3["3. 후처리 및 STEP 내보내기"]
        direction LR
        K["아일랜드 브리지"] --> L["UnifySameDomain"]
        L --> M["STEP 정규화"]
        M --> N["검증 + STEP 저장"]
    end

    S1 --> S2 --> S3
```

| 단계 | 진입점 | 진행 구간 |
| :--- | :--- | :---: |
| 로드 + 계층 평탄화 | `core/step_io.py::load_step_assembly` | – |
| 테셀레이션 | `core/tessellation.py::tessellate_assembly` | 0 – 0.35 |
| Pass 1 광선 투사 | `core/visibility.py::analyze_visibility` | 0.40 – 0.80 |
| Pass 2 탈출 검사 | 동일 | 0.80 – 0.97 |
| 힐링 + 선택적 홀 메우기 | `core/solidifier.py` | 0.06 – 0.12 |
| 내부 코어 생성 | `_build_analytic_interior_core` | 0.20 – 0.32 |
| 불리언 Fuse | `_batch_fuse_safe` | 0.40 – 0.80 |
| 공동 소거 / 브리지 / 통합 | `_remove_closed_void_shells`, `_connect_floating_islands` | 0.82 – 0.91 |
| STEP 정규화 + 검증 | `_sanitize_for_step_compat`, `validate_shape` | 0.94 – 1.00 |

아래에서 사용하는 기호는 다음과 같습니다. $D$ 는 어셈블리 바운딩 박스의 대각선,
$D_i$ 는 개별 부품의 대각선, $A_i$ 는 부품의 B-Rep 표면적, $T$ 는 삼각형 수,
$\tau$ 는 최소 가시 비율(`min_visible_ratio_pct / 100`)입니다.

---

## 2. STEP 어셈블리 파싱 (XCAF)

### 2.1 라벨 그래프와 배치 합성

STEP AP214/AP242 어셈블리는 XCAF 문서로 읽힙니다. 이 문서는 제품 정의, 어셈블리,
인스턴스(참조), 하위 형상으로 이루어진 **라벨 그래프**입니다. 각 인스턴스 라벨은
`TopLoc_Location`, 즉 강체 변환을 가집니다.

```math
T = \begin{bmatrix} R & \mathbf{t} \\ \mathbf{0}^\top & 1 \end{bmatrix},
\qquad R \in SO(3),\; \mathbf{t}\in\mathbb{R}^3 .
```

루트 제품 $p_0$ 에서 자식 인스턴스 $p_1,\dots,p_k$ 로 내려가며 전역 배치를 합성합니다.

```math
T_{\text{global}} = T_{p_0}\,T_{p_1}\cdots T_{p_k},
\qquad \mathbf{x}_{\text{world}} = T_{\text{global}}\,\mathbf{x}_{\text{local}} .
```

참조 라벨은 재귀적으로 해석되므로(`XCAFDoc_ShapeTool.IsReference_s` +
`GetReferredShape_s`), 동일 부품이 여러 번 인스턴싱되어도 하나의 형상과 $k$ 개의
배치만 남습니다. 그다음 **리프 솔리드와 자유 껍질**을 추출합니다.

```math
\partial\Omega_i = \text{solids}(\text{shape}) \;\cup\; \text{shells}(\text{shape})\setminus \text{solids},
```

다중 바디 부품은 `[Body k]` 리프로 분할됩니다. 이 정규화 덕분에 이후 파이프라인은
형상 종류와 무관하게 동작합니다. 즉 하위 단계 전체가 전역 배치가 적용된
`TopoDS_Shape` 를 가진 `PartNode` 의 평면 리스트 위에서 실행됩니다.

### 2.2 기하 불변량

각 리프에 대해 OpenCASCADE 의 정밀 B-Rep 적분 속성(`BRepGProp`)을 메쉬가 아니라
B-Rep 면(평면, 원통, NURBS 등)에서 해석적으로 계산합니다.

```math
V = \int_{\Omega} dV
  = \frac{1}{3}\int_{\partial\Omega}\mathbf{x}\cdot\mathbf{n}\,dA ,
\qquad
A = \int_{\partial\Omega} dA ,
```

- **부피** $V$ ($\nabla\cdot\mathbf{x}=3$ 에 대한 발산 정리) 및 **표면적** $A$.
- **축 정렬 바운딩 박스** — `Bnd_Box` 로 계산한 형상별 타이트 박스.
- **면 수** — `TopExp_Explorer(..., TopAbs_FACE)`.

이 불변량들은 분류 임계값, 불리언 연산의 부피 가드, 최종 검증 리포트에 사용되므로
테셀레이션 근사값이 아니라 정밀값이어야 합니다.

### 2.3 단위와 비ASCII 경로

리더는 `Interface_Static("xstep.cascade.unit")` 에서 길이 단위를 읽고(기본 `MM`)
라이터에 그대로 전달합니다. OCCT 의 파일 API 가 모든 플랫폼에서 유니코드를 지원하지
않으므로, 비ASCII 문자가 포함된 경로는 임시 ASCII 디렉터리로 복사해 읽고/쓴 뒤 결과를
원래 위치로 되돌립니다(`core/step_io.py` 의 `_ensure_ascii_read_path`).

---

## 3. 2-Pass 외관 가시성 분석

"부품 $i$ 가 외부에서 보이는가?"라는 질문은 삼각 메쉬에서 답한 뒤 B-Rep 면으로
되돌려 매핑됩니다. 메쉬는 **분석에만** 사용되며 **출력 STEP 에는 절대 포함되지
않습니다**.

### 3.1 부품/면 추적이 가능한 테셀레이션

`BRepMesh_IncrementalMesh` 가 어셈블리 크기에서 유도한 선형 편차와 소형 부품용
개별 상한으로 각 부품을 테셀레이션합니다.

```math
\delta_L = \max\!\left(0.05,\; 0.0025\,D\right),
\qquad
\delta_i = \min\!\left(\delta_L,\; \max\!\left(0.02,\; 0.02\,D_i\right)\right),
\qquad
\alpha = 0.5\ \text{rad}.
```

OCCT 의 Python 바인딩(OCP)은 C++ 호출 동안 Python GIL 을 점유하는 반면,
`BRepMesh_IncrementalMesh(..., theInParallel=True)` 는 단일 호출 내부의 모든 면을
OCCT 네이티브 C++ 스레드 풀(`OSD_Parallel`)에 분배합니다. 따라서 부품을 하나씩
메싱하면 소형 부품에서 멀티코어 CPU 가 유휴 상태가 됩니다. 구현은 부품을 로그 편차
버킷으로 묶어(`mesh_shapes_in_parallel_buckets`)

```math
b_i = \left\lfloor \frac{\ln \delta_i}{\ln 1.5} \right\rfloor,
\qquad
\delta_{\text{bucket}}(b) = \min_{i:\, b_i = b} \delta_i ,
```

버킷별 `TopoDS_Compound` 를 구성하고 가장 조밀한 버킷부터 일괄 메싱하므로, 모든 면이
항상 $\delta_i$ 이하의 편차 정밀도를 보장받으면서 전체 C++ 스레드를 포화시킵니다.
인스턴스 배치 변환(`TopLoc_Location`)은 면당 $3\times 4$ 아핀 행렬 NumPy 벡터 연산으로
적용됩니다(`extract_shape_triangles`).

삼각형은 단일 전역 버퍼에 병렬 배열과 함께 추가됩니다.

```math
\texttt{tri\_part\_id}[t],\quad \texttt{tri\_face\_id}[t],\quad
a_t = \tfrac{1}{2}\left\|(\mathbf{v}_1-\mathbf{v}_0)\times(\mathbf{v}_2-\mathbf{v}_0)\right\|,
\quad
\hat{\mathbf{n}}_t = \frac{(\mathbf{v}_1-\mathbf{v}_0)\times(\mathbf{v}_2-\mathbf{v}_0)}{\left\|\cdot\right\|}.
```

`TopAbs_REVERSED` 면은 감기를 뒤집어 $\hat{\mathbf{n}}_t$ 가 항상 바깥을 향하도록
보정하고, `trimesh.Trimesh` 는 `process=False` 로 생성해 삼각형 인덱스가 **병합되거나
재정렬되지 않도록** 합니다. 덕분에 하나의 삼각형 히트를 정확한 `PartNode` 의 정확한
`TopAbs_FACE` 로 역추적할 수 있습니다. 이것이 근사적 가시성 판정과 정밀 B-Rep 출력을
연결하는 다리이며, 캐시된 `TessellatedAssembly` 는 이후 솔리드화 단계의 내부 코어
생성에서도 재사용되어(`build_subset_trimesh`) 유지 부품을 다시 테셀레이션하지 않습니다.

### 3.2 Fibonacci 구면 시점

시점 방향은 $S^2$ 위의 Fibonacci(황금각) 나선입니다. $i=0,\dots,n-1$ 와
$u_i=(i+\tfrac{1}{2})/n$ 에 대해

```math
z_i = 1-2u_i,\qquad
\theta_i = \pi\left(1+\sqrt{5}\right)u_i,\qquad
\mathbf{v}_i = \left(\sqrt{1-z_i^2}\cos\theta_i,\ \sqrt{1-z_i^2}\sin\theta_i,\ z_i\right).
```

$z$ 가 균일하므로 각 셀의 면적이 $4\pi/n$ 으로 같고, 황금각 증분 덕분에 연속 샘플이
서로 멀리 떨어집니다. 따라서 위도/경도 격자처럼 극점에 샘플이 몰리지 않으면서 적은
$n$ 으로 구면을 고르게 덮을 수 있습니다. 프리셋은 **Fast 26**, **Standard 64**,
**Fine 162** 입니다.

### 3.3 Pass 1 — 외부에서 안쪽으로 쏘는 직교 광선 격자

시점 $i$ 에서 카메라는 $\mathbf{d}_i=-\mathbf{v}_i$ 방향을 바라보며, 위치는 다음과
같습니다.

```math
\mathbf{o}_i = \mathbf{c} + R\,\mathbf{v}_i,\qquad
R = 0.525\,D,\qquad
\mathbf{c}=\tfrac{1}{2}(\mathbf{b}_{\min}+\mathbf{b}_{\max}).
```

$m\times m$ 샘플의 정사각 격자가 시점 평면의 $[-R,R]^2$ 를 덮고, 간격은
$s=2R/(m-1)$ 이며, 내접 원판으로 제한합니다.

```math
u_j^2+v_j^2 \le 1.04\,R^2
```

(제한하지 않으면 모서리 광선의 약 21 % 가 낭비됩니다.) 각 시점은 황금비 기반
서브픽셀 지터로 오프셋됩니다.

```math
j_x^{(i)} = \left(\left\{\varphi\,i\right\}-\tfrac{1}{2}\right)s,\qquad
j_y^{(i)} = \left(\left\{\varphi^{-2}i\right\}-\tfrac{1}{2}\right)s,\qquad
\varphi=\frac{1+\sqrt{5}}{2},
```

이 지터는 시점별 샘플링 격자를 저불일치(low-discrepancy) 합집합으로 만들어 얇은 리브,
방열핀, 볼트 머리의 체계적 앨리어싱을 막습니다.

각 광선은 BVH(`trimesh` 광선 인터섹터, Intel Embree 기반)와 **첫 히트만** 교차합니다(`intersects_first`).

```math
h_t \in \{0,1\},\qquad
H_i = \sum_{t\in \text{part } i} h_t .
```

`embreex` 는 `EmbreeScene.run()` 내부에서 단일 C++ 루프를 실행하되 Python GIL 을
해제(`nogil`)하므로, 메인 스레드에서 BVH 를 1회 커밋한 뒤 시점들을 `ThreadPoolExecutor`
(공유 BVH 메모리 대역폭 포화 지점인 워커당 최대 12스레드)로 병렬 실행합니다. 완료된
시점의 히트 인덱스는 메인 스레드에서 `np.bincount` 로 누적하여 단일 스레드 실행과
비트 단위로 완전히 동일한 결과를 보장합니다.

### 3.4 히트 수에서 노출 면적으로 (Cauchy 적분 기하학)

히트 수는 그 자체로 면적이 아닙니다. 하나의 광선이 아주 큰 삼각형에 맞을 수도,
아주 작은 삼각형에 맞을 수도 있기 때문입니다. 이 추정기는 Cauchy 표면적 공식을
사용합니다. 표면적 $A$ 인 물체를 무작위 방향에서 바라볼 때 **평균 투영 면적**은

```math
\overline{A_{\parallel}} = \frac{A}{4}
```

입니다. $n_v$ 개 시점에서 광선 한 개의 발자국(footprint)이 $s^2$ 이므로, 시점당
샘플링된 투영 면적은 $H_i s^2 / n_v$ 입니다. 따라서

```math
\widehat{A}_{\text{vis},i} = \frac{4\,H_i\,s^2}{n_v}.
```

코드는 이 Cauchy 추정값과 히트된 삼각형들의 순수 면적 합 중 **보수적인 최솟값**을
사용합니다.

```math
\widetilde{A}_i = \min\!\left(\sum_{t:\ h_t>0} a_t,\ \ \widehat{A}_{\text{vis},i}\right),
\qquad
\rho_i = \min\!\left(1,\ \frac{\widetilde{A}_i}{A_i}\right).
```

**왜 최솟값인가?** 히트된 삼각형의 면적 $a_t$ 를 모두 더하면 스치는(grazing) 삼각형을
과대평가합니다. 광선 한 개가 50 mm² 짜리 면 전체를 노출된 것으로 표시할 수 있기
때문입니다. Cauchy 항은 히트 수를 삼각형 크기와 무관하게 면적으로 환산하지만 방향
분포가 등방적이라는 가정을 사용하므로, 강하게 비볼록한 물체에서는 근사값일 뿐입니다.
두 추정값의 최솟값을 취하면 보수성이 유지됩니다. 즉 두 추정기가 모두 유의미한 면적이
보인다고 동의할 때만 부품을 노출된 것으로 판정합니다.

### 3.5 Pass 2 — 내부에서 외부로 쏘는 반구 탈출 검사

$\rho_i$ 가 작은 부품은 모호합니다. 숨은 내부 부품과, 작지만 실제로 외부에 있는
부품(볼트, 커넥터, 보스 등)은 둘 다 첫 히트가 거의 없기 때문입니다. 2차 검사는 반대
방향을 봅니다. 즉 부품 **자신의 표면에서 바깥으로** 광선을 쏘아 무한히 탈출하는지
확인합니다.

경계(borderline) 집합은 다음과 같습니다.

```math
B=\left\{\,i \;:\; \rho_i < \tau_2 \,\right\},
\qquad
\tau_2 = \max\!\left(2.5\,\tau,\ 0.025\right).
```

각 $i\in B$ 에 대해 $n_s=\min(48,\max(12,T_i))$ 개 삼각형을 **면적 비례**로
샘플링하고($P(t)=a_t/A_i$), $K=32$ 개 반구 방향을 생성합니다.
$z_j=(j+\tfrac{1}{2})/K$ 는 반구에서 균일한 면적 측도를 주며($z$ 와 $\theta$ 가 균일 →
면적 요소 균일), 각 삼각형의 로컬 프레임 $(\mathbf{u},\mathbf{w},\hat{\mathbf{n}})$
으로 회전시킵니다.

```math
\mathbf{r}_j = h_{x,j}\,\mathbf{u} + h_{y,j}\,\mathbf{w} + h_{z,j}\,\hat{\mathbf{n}},
\qquad
\mathbf{o}_j = \mathbf{c}_t + \epsilon\,\hat{\mathbf{n}},
\qquad
\epsilon=\max\!\left(2\times10^{-4}D,\ 0.01\right).
```

탈출 비율은 아무것도 맞지 않은 광선의 비율입니다.

```math
e_i = \frac{1}{n_s K}\sum_{s=1}^{n_s}\sum_{j=1}^{K}
\mathbf{1}\!\left[\text{ray }(s,j)\text{ escapes}\right].
```

무작위 표면 샘플은 메인 스레드(`default_rng(42)`)에서 결정론적 순서로 먼저 생성한 뒤
`intersects_any` 배치만 동일한 `ThreadPoolExecutor` 로 분배하므로, 스레드 수와 무관하게
정확한 RNG 결정성이 유지됩니다.

### 3.6 분류 규칙

가시성 점수는 두 패스를 합치며, 외관 개구부를 통해 직접 강하게 노출된 대형 캐리어 부품(커넥터 탑재 PCB 등)은 보조 구조 규칙으로 함께 보존합니다.

```math
v_i = \max\!\left(\rho_i,\ e_i\right),
\qquad
E_{\text{direct}}(i) = \Bigl(H_i \ge 500 \ \wedge\ A_i\,\rho_i \ge 12.0\text{ mm}^2 \ \wedge\ \rho_i \ge 0.2\,\tau\Bigr),
```

```math
\text{status}(i)=
\begin{cases}
\text{External (keep)} & \bigl(v_i \ge \tau \ \vee\ E_{\text{direct}}(i)\bigr) \ \text{and}\ V_i \ge V_{\min},\\[2pt]
\text{Internal (drop)} & \text{otherwise}.
\end{cases}
```

- $\tau$ = `min_visible_ratio_pct / 100` (기본 $0.005$ = 0.5 %).
- $E_{\text{direct}}(i)$ 는 하우징 개구부를 향해 직접 많은 1차 광선을 받는 대형 PCB(노출 가장자리 면적이 넓지만 내부 영역 때문에 $\rho_i$ 가 희석된 부품)를 보존하는 반면, 틈새 너머 소량만 비치는 내부 기어·베어링은 그대로 제거합니다.
- $V_{\min}$ (`min_part_volume_mm3`)은 선택적 부피 하한이며 기본 비활성화입니다.
- 사용자 오버라이드 $u_i$ (부품 테이블에서 Keep/Drop 토글)는 항상 우선합니다.
  분류는 `auto_status` 만 갱신하고 `user_overridden` 이 설정된 경우 `keep` 은
  건드리지 않습니다.

따라서 최종 B-Rep 목록은

```math
\text{kept} = \{\,i : \text{status}(i)=\text{External} \text{ or } u_i=\text{Keep}\,\}
```

입니다. 유지된 부품 중 히트되었거나(또는 Pass 2 에서 탈출한) B-Rep 면은
`part_visible_faces` 로 기록되어 "보존을 약속한 외관"의 감사 추적이 됩니다.

---

## 4. 정밀 B-Rep 솔리드화

솔리더는 유지된 외관 면을 수정하지 않고, 외관 솔리드에 절단(cut)을 적용하지도
않습니다. 오직 (a) **완전히 내부에 있는** 새 재료를 만들고 (b) **합집합(union)** 을
부피 가드 아래에서 적용할 뿐입니다.

### 4.1 힐링

유지된 각 형상은 `BRepCheck_Analyzer(..., parallel=True)`(`make_brep_check_analyzer` 를
통한 C++ 병렬 검증)로 검사하고, 유효하지 않으면 `ShapeFix_Shape` 로 복구합니다. 자유
껍질(shell)은 `BRepBuilderAPI_MakeSolid` + `ShapeFix_Solid` 로 솔리드로 승격합니다.
힐링에 실패한 부품은 Fuse 대상에서 제외하고 리포트합니다.

### 4.2 선택적 소형 홀 메우기 (기본 비활성)

`remove_small_holes` 가 켜져 있으면 원통면을 오목 보어(bore)로 분류합니다. 표면점
$\mathbf{x}$, 바깥 법선 $\mathbf{n}$, 원통 축 $\mathbf{a}$, 축 위의 최근접점
$\mathbf{x}_a$ 에 대해 다음을 만족하면 내부 홀입니다.

```math
\frac{\mathbf{x}_a-\mathbf{x}}{\left\|\mathbf{x}_a-\mathbf{x}\right\|}\cdot\mathbf{n} > 0,
```

즉 바깥 법선이 **축을 향해** 향합니다(재료가 보어 바깥에 있음). 반지름이
$r\le d_{\max}/2$ 이면 `BRepAlgoAPI_Defeaturing` 으로 보어를 제거하고(최소 둘러싸인
면적 $\pi r^2\cdot1.1$ 의 `ShapeUpgrade_RemoveInternalWires` 동반), 다음 가드를
적용합니다.

```math
V' \ge 0.98\,V,
```

안정성을 위해 면이 $\le 250$ 개이고 홀 면이 $\le 16$ 개인 솔리드로 제한합니다. 이
기능은 외관 형상을 의도적으로 변경하므로 기본적으로 꺼져 있습니다.

### 4.3 해석적 내부 코어

"재료를 더하는" 유일한 단계입니다. 패딩된 복셀 격자에서 계산하지만 결과는 **해석적**
프리미티브(원통, 동축 중공 원통 튜브, 내부 구멍 보존 평면 프리즘)로 변환되며 복셀 면은
결코 출력되지 않습니다.

**격자.** 최대 범위 $L_{\max}=D$ 와 해상도 $R$ (`core_grid_resolution`, 기본 120,
$[64,180]$ 으로 클램프)에 대해

```math
h = \frac{L_{\max}}{R},\qquad
\text{pad}=\left\lceil g/h \right\rceil + 3,\qquad
\text{dims} = \left\lceil \mathbf{e}/h \right\rceil + 2\,\text{pad} + 1,
```

여기서 $g$ 는 `core_bridge_gap_mm` 입니다.

**정밀 3D 솔리드 복셀화.** 병합 메쉬의 표면만 두껍게 표시하면 외벽 금속과 내부 공동이
혼동되어 좁은 나사구멍이나 베어링 간극이 인위적으로 막힐 수 있습니다. 대신 유지되는 각
폐합 부품을 자체 경계 상자 영역에서 3축 Embree 광선 패리티(`multiple_hits=True`, 경계
스침 방지를 위한 미세 무리수 오프셋 적용)로 병렬 복셀화(`_voxelize_kept_solids`)하고,
3축 중 2축 이상이 내부로 판정한 복셀을 솔리드 $S[i,j,k]=1$ 로 표시합니다(1복셀 미만의
극박판 부품만 표면 교차 폴백). 공기 영역은 $A = \neg S$ 입니다.

**목 조임(throat-pinching) 기반 공동 분리.** 외관의 축 방향·원주면 나사구멍, 샤프트 주변
리세스, 중앙 중공축 관통 보어는 외부와 연결되거나 국부 반경이 좁아 항상 외부 공기에
남습니다. 각 공기 복셀에서 가장 가까운 솔리드 벽까지의 유클리드 거리(mm)를
$D_A = \mathrm{EDT}(A)\cdot h$ 로 두면, $g/h \ge 0.75$ 일 때

```math
O_{\text{open}} = \left\{\,x \in A \;:\; D_A(x) > g\,\right\},
\qquad
C_{\text{seed}} = \left\{\,x \in O_{\text{open}} \;:\; \text{label}(x) \neq \text{label}(\mathbf{0})\,\right\},
```

```math
C_{\text{base}} = \left\{\,x \in A \;:\; \mathrm{EDT}(\neg C_{\text{seed}})(x)\cdot h \le g + h\,\right\}
```

을 계산합니다($+h$ 보정은 $D_A > g$ 의 격자 양자화로 인한 1복셀 벽면 틈을 제거합니다).
$S \cup C_{\text{base}}$ 를 장벽으로 두고 모서리 $\mathbf{0}$ 에서 플러드 필을 수행하면
정확한 외부 공기 $A_{\text{ext}}$(외부 공간, 모든 축·반경 나사구멍, 샤프트 주변 리세스,
중앙 중공축)와 순수 내부 공동 $A_{\text{cav}} = A \setminus A_{\text{ext}}$ 가 분리됩니다.

**안전 코어 및 제어된 내벽 용접 오버랩.** $D_{\text{ext}} = \mathrm{EDT}(\neg A_{\text{ext}})\cdot h$,
$D_{\text{cav}} = \mathrm{EDT}(\neg A_{\text{cav}})\cdot h$ 로 두고, 넓은 개방 외부 공기
$A_{\text{open}}$ 으로부터 $\max(\texttt{core\_inset\_mm}, 2.2h)$, 좁은 외부 통로로부터 $0.6h$
이상 떨어진 내부 공동 복셀과, 외부 공기 보호 여백을 만족하는 인접 내벽 솔리드 용접 림을
결합합니다.

```math
C_{\text{weld}} = \left\{\,x \in S \;:\; D_{\text{cav}}(x) \le \max(1.2, 2.0h)\ \land\ D_{\text{ext}}(x) \ge \max(1.25, 1.6h)\,\right\},
```

```math
C_{\text{safe}} = C_{\text{cav,safe}} \cup C_{\text{weld}}.
```

$2.2h$ 여유는 한 해석적 슬래브 높이($\approx 2h$)보다 의도적으로 큽니다. 축 정렬 슬래브의
평평한 단면은 경사진 자유곡면 외관을 슬래브 높이만큼 가로지를 수 있으므로, 여유가 작으면
얇은 경사 자유곡면 벽에 면분할 코어가 계단 형상으로 드러나고, 큰 여유는 코어를 외관
뒤에 엄격히 머물게 합니다.

**26방향 하늘 가시성 제거.** 원시 공기 $A = \neg S$ 에서 완전히 밀폐되지 않았던
$C_{\text{safe}}$ 의 공기 복셀마다 26개 격자 방향(6면 + 12모서리 + 8코너 법선)

```math
\mathcal{D}_{26} = \left\{\frac{(d_x,d_y,d_z)}{\left\|(d_x,d_y,d_z)\right\|} \;:\; d_{x,y,z}\in\{-1,0,1\},\ (d_x,d_y,d_z)\neq\mathbf{0}\right\}
```

으로 광선을 쏘아 하늘 가시 비율 $\varsigma(x) \ge 0.15$ 인 복셀을 1복셀 안전 여백과 함께
제거합니다(`ThreadPoolExecutor` 에서 4,000복셀 청크 병렬 평가).

**슬라이싱 축.** 축마다 최대 12개 구멍 채움 단면 $C$ 의 원형도
$\kappa(C)=\pi r_{\max}^2 / |C|$ 평균이 가장 큰 축을 압출 방향으로 선택합니다.

**해석적 프리미티브 추출(2D 구멍 및 중공축 보존).** 기본 슬래브 두께
$w=\max(2,\mathrm{round}(3/h))$ 복셀(≈3 mm)에서 출발해 누적 단면 $\mathrm{IoU} \ge 0.94$
이고 내부 구멍 면적이 15 % 이상 급증하지 않는 동안 슬래브를 탐욕적으로 확장하며, 슬래브
단면은 교집합 $C_k = \bigcap_{j\in\text{slab}} C_{\text{safe}}[:,:,j]$ 으로 계산합니다.
**단면 내부의 2D 구멍(중앙 중공축, 축 방향 보어 등)은 절대 채우지 않으며**, 20 mm² 이상인
각 연결 요소를 다음 3종의 순수 해석적 B-Rep 프리미티브로 변환합니다.

- **솔리드 원통**: 구멍이 없고 원형도 $\ge 0.84$, 무게중심 기준 내접 반지름 $r^{\ast}\ge 2.5$ mm
  일 때 생성하며, 인접 동축 원통은 보수적 반지름 $r_{\text{merged}}=\min(r_1,r_2)-\tfrac{1}{2}\Delta c$
  로 병합합니다.
- **동축 중공 원통 튜브**: 외곽이 원형($\ge 0.84$)이고 $r_{\text{out}}$ 내부의 모든 구멍이
  동심 내경 $r_{\text{in}}$ 안에 포함되며 벽 두께 $r_{\text{out}}-r_{\text{in}}\ge 1.5$ mm, 환형
  충족률 $\ge 0.78$ 일 때 `BRepBuilderAPI_MakeFace`(반전 내부 원 와이어 추가) +
  `BRepPrimAPI_MakePrism` 으로 생성하여 중공축을 완전히 개방 상태로 유지하면서 주변
  공동만 정밀하게 채웁니다.
- **구멍 보존 폴리곤 프리즘**: 1복셀 침식 단면의 외곽 CCW 윤곽선과 모든 내부 구멍의 CW
  윤곽선을 `approximate_polygon` 으로 단순화해 압출합니다.

세 종류 모두 평면과 원통으로만 이루어진 순수 해석적 B-Rep 프리미티브이므로 내보낸 STEP
파일에 삼각화된 "복셀 느낌"이 전혀 남지 않습니다.

### 4.4 정밀 우선 불리언 Fuse

면이 접하거나 거의 일치하는 경우(결합 플랜지, 베어링 시트, 기어 이) 정밀 B-Rep
불리언은 수치적으로 매우 민감합니다. 구현은 절대 느슨한 공차로 시작하지 않습니다.

```math
\text{fuzzy schedule} = \left(0,\ 10^{-5},\ 10^{-4},\ 10^{-3},\ 5\times10^{-3}\right)
\ \text{mm}.
```

부피 $v_1,v_2$ 인 두 형상의 결과는 다음을 만족할 때만 채택됩니다.

```math
V_{\min} = \max(v_1,v_2)-\max\!\left(0.5,\ 0.01\min(v_1,v_2)\right)
\;\le\; V_{\text{fused}} \;\le\;
1.01\,(v_1+v_2)+1 .
```

이 가드는 "유효해 보이지만 실제로는 한쪽 피연산자를 잃어버린" 고전적 조용한
실패(탄젠트 면 붕괴, 분리된 도구, 공차 흡수)를 걸러냅니다. 정밀 Fuse 가 실패하거나
가드를 통과하지 못할 때만 공차를 한 단계씩 올립니다.

배치 경로는 더 엄격합니다. 다중 도구 `BRepAlgoAPI_Fuse`(`SetRunParallel(True)` 및
전역 `BOPAlgo_Options.SetParallelMode_s(True)`)는 **오직 $\text{fuzzy}=0$ 에서만** 시도하고,
다음 조건이면 채택합니다.

```math
V_{\text{fused}} \ge 0.99\max_i v_i
\quad\text{and}\quad
V_{\text{fused}} \le 1.01\sum_i v_i + 1,
```

아니면 **공간 근접 기반 균형 이진 트리 Fuse**로 폴백합니다. 각 트리 레벨에서 바운딩
박스 중심이 가장 가까운 피연산자 쌍을 탐욕적으로 묶어 인접 바디끼리 균형 있게 병합
($O(N^2)$ 선형 누적 체인 대신 $O(N\log N)$ 면 교차 성장)하며, 각 쌍은 $\text{fuzzy}=0$ 부터
일정을 다시 시작합니다(한 라운드 전체에서 병합이 하나도 없을 때만 순차 복구 패스로
전환). 배치 전체의 공차를 한꺼번에 느슨하게 하면 *모든* 탄젠트 접촉이 동시에
손상되므로, 쌍별 승격으로 피해를 국소화합니다.

**2계층 Fuse.** $v_i \ge 0.015\sum_j v_j$ (유지 부피의 최소 1.5 %)인 부품(하우징,
커버, 로터)과 해석적 코어를 먼저 Fuse 하고 **즉시** 폐합 공동 껍질을 소거합니다.
그다음 나머지 소형 부품(커넥터, 나사, 브래킷)을 Fuse 합니다. 숨은 공동을 일찍
제거하면 내부 기어 이와 포켓이 이후 교차에 참여하지 않으므로 슬리버 생성과 실패율이
줄어듭니다.

### 4.5 폐합 공동 껍질 소거

"솔리드"가 빈 공동을 품을 수 있습니다.

```math
V(\Omega) = V_{\text{outer}} - \sum_{j} V_{\text{void},j}.
```

솔리드화 이후에는 $\sum_j V_{\text{void},j}=0$ 을 만족해야 단면 절단 시 외곽 스킨
내부가 항상 재료로 보입니다.

**다중 껍질(다중 쉘) 경우.** `TopoDS_Shell` 이 두 개 이상이면
`BRepClass3d.OuterShell_s` 로 외곽 껍질을 찾고, 실패하면 각 껍질을 후보 솔리드로
승격해 가장 큰 부피를 둘러싸는 것을 고릅니다. 외곽 껍질만으로 솔리드를 재구성하면
$V' = V_{\text{outer}}$ 가 되고, 다음 조건에서 채택합니다.

```math
V' \ge 0.999\,V .
```

**숨은 단일 껍질 경우.** 힐링과 불리언 연산은 폐합 공동을 바깥 경계와 **같은**
`TopoDS_Shell` 안에 넣을 수 있습니다. 그러면 껍질 수는 1로 유지되지만 부품은 여전히
속이 비어 있습니다. 이것은 B-Rep 의 면 인접 그래프로 검출합니다.

```math
G_F=(V_F,E_F),\qquad
V_F=\{\text{faces}\},\qquad
(u,v)\in E_F \iff u \text{ and } v \text{ share a B-Rep edge}.
```

$G_F$ 의 연결 요소를 BFS 로 계산합니다. OCP 8.x 에서 `MapShapesAndAncestors` 의 형상
리스트를 Python 으로 반복하면 엣지당 바인딩 오버헤드가 매우 크므로, 구현은 면과 엣지의
`TopExp.MapShapes_s` 인덱스 맵과 면별 `TopExp_Explorer(..., TopAbs_EDGE)` 역탐색으로
동일한 인접 그래프 $G_F$ 를 10배 이상 빠르게 구축합니다. 가장 바깥 요소(바운딩 박스
대각선 최대, 동률이면 면 수가 많은 쪽)를 `BRep_Builder` 로 껍질로 재구성하고,
솔리드로 변환한 뒤 `ShapeFix_Solid` 로 힐링하고 `BRepLib.OrientClosedSolid` 로 바깥
방향을 맞춘 다음 다음 조건에서 채택합니다.

```math
V' \ge 0.95\,V .
```

5 % 완화는 요소 부피가 껍질 중첩의 근사 지표일 뿐이기 때문입니다. 물리적으로 불가능한
재료 손실은 여전히 거부됩니다.

### 4.6 이격된 외관 아일랜드 브리지

Fuse 후 솔리드가 둘 이상 남으면, 가까운 아일랜드는 삭제하지 않고 **숨은 내부 핀**으로
연결합니다. 주 바디 $M$ (최대 부피)과 아일랜드 $I$ 에 대해

**단계 1 — 사전 필터링 및 내부 포함 여부 확인.** 메싱 전 반전된 음의 체적 공극 아티팩트(`_shape_volume(I) < debris_vol_tol`)와 $10^{-4}\text{ mm}$ 미만 퇴화 슬리버를 먼저 제외합니다. 남은 아일랜드 $I$ 가 $M$ 안에 완전히 들어 있을 때만 건너뜁니다(`_is_solid_inside`, $M$ 의 `BRepClass3d_SolidClassifier` 캐시 재사용). 즉 바운딩 박스가 중첩되고 무게중심이 `TopAbs_IN` 이며 **동시에** X/Y/Z 극점 및 최대 64개의 균등 샘플링 경계 정점이 모두 `TopAbs_IN`/`TopAbs_ON` 인 경우에만 내부로 판정합니다. 경계 정점 중 단 1개라도 외부(`TopAbs_OUT`, 예: 내부 캐리어 PCB에 붙어 외부 개구부로 돌출된 `XT60` 전원 커넥터)에 있으면 외관 아일랜드로 보존합니다.

**단계 2 — 클린 메쉬 최근접 표면 쌍 탐색 및 가림 순위화.** 재메싱 직전 `BRepTools.Clean_s` 로 혼합 편차 캐시 삼각화를 정화(OCCT 8 에서 새 결합 솔리드 재메싱 시 수백 초 걸리는 병목 방지)한 뒤 `mesh_shapes_in_parallel_buckets` 로 `0.25 mm` 병렬 메싱합니다. `cKDTree.query(..., workers=-1)` 와 표면 법선 광선으로 후보를 찾고, 26방향 하늘 가시성(`sky_frac`)이 낮은 순서로 정렬해 핀이 외부 개구부를 가로지르지 않고 가려진 뒷면 안쪽에 숨도록 선택합니다.

```math
d_{\min}=\min_{a\in I,\; b\in M}\left\|a-b\right\|,\qquad
(a^{\ast},b^{\ast})=\arg\min .
```

**단계 3 — 간극 임계값 검사 및 웨이브 지연.** $d_{\min} > g_{\max}$ (`max_island_gap_mm`, 기본 3 mm)이면 다음 웨이브로 미루거나(`keep_largest_only` 시 최종 제외) 보류합니다. 또한 현재 웨이브에 이미 등록된 더 큰 서브어셈블리의 바운딩 박스와 $g_{\max}$ 이내로 인접한 소형 파트는 다음 웨이브로 지연(`wave_bboxes`)시켜, 먼저 결합된 서브어셈블리에 짧은 핀으로 깔끔하게 연결되도록 합니다.

**단계 4 — 해석적 핀 브리지 생성 및 `(island + pin)` 사전 검증.** `cl_main` 보다 가벼운 `cl_isl` 림 검사를 먼저 수행하고, 생성된 원통 핀(반지름 스케줄 `0.18–0.60 mm`)을 소형 아일랜드 $I$ 와 먼저 결합(`~0.02 s`)해 핀 결함이 전체 `main_solid` 배치 불리언을 오염시키지 않도록 사전 검증합니다.

**단계 5 — 다중 웨이브 배치 Fuse, 기준선 인식 폴백 및 공동 제거.** 최대 8개 웨이브를 반복하며, 각 웨이브에서 사전 검증된 모든 `(island + pin)` 조합을 **단 1회의 병렬 `BRepAlgoAPI_Fuse`** 로 `main_solid` 에 결합합니다(부피·유효성·`base_int_wave` 내부 엣지 가드 적용). 배치 결합이 실패한 경우에만 사전 결합된 `(island + pin)` 과 `_fuse_two_safe(..., base_int_hint=...)` 순차 폴백으로 전환하며, 결합 후 내부 공동을 소거합니다.

핀은 짧고 가늘며 거의 접촉한 부품 사이의 내부 클리어런스에 놓이므로, 외관 뷰와
조인트 영역 밖의 단면에서는 보이지 않습니다.

### 4.7 동일 곡면 통합

`ShapeUpgrade_UnifySameDomain(shape, unifyEdges=True, unifyFaces=True,
concatBSplines=False)` 는 동일 평면/동일 원통 면과 공유 엣지를 병합합니다(보통 불리언
분할로 조각난 면을 원래 모델링 면으로 되돌립니다). 이때 구면(`GeomAbs_Sphere`),
토러스(`GeomAbs_Torus`), 원추(`GeomAbs_Cone`) 패치가 360° 닫힌 주기 곡면으로 합쳐지면
3D 커브 전용 STEP 내보내기 과정에서 극점/이음새 방향이 뒤집히거나 외곽 접촉 핀치 홀이
재발할 수 있으므로, 구면·토러스·원추 면의 모든 경계 엣지는 `KeepShape` 로 보호합니다.
또한 병합이 병리적으로 이음새를 다시 열거나 극미세 엣지를 만들 수 있으므로, 다음 조건을
모두 만족하고 비매니폴드·동일 방향 불일치(`mismatched_ori_edges`)·sub-Parasolid 엣지·외곽
접촉 홀 면 수가 악화되지 않을 때만 결과를 채택합니다.

```math
\text{solids}'=\text{solids},\qquad
\text{shells}'\le\text{shells},\qquad
\text{watertight}'=\text{true},\qquad
\frac{|V'-V|}{V}<0.01,\qquad
\frac{|A'-A|}{A}<0.02 .
```

그렇지 않으면 병합 전 형상을 유지합니다.

---

## 5. 크로스 커널 STEP 정규화

최종 형상은 OCCT 8.x 뿐 아니라 **Parasolid(SolidWorks)** 와 **OCCT 7.x 뷰어(CAD Assistant)**
모두에서 왕복(round-trip) 후에도 정상 솔리드로 열려야 합니다. "솔리드가 서피스로 깨짐"
문제는 두 커널의 엄격성 기준에서 비롯됩니다.

- **Parasolid / SolidWorks 매니폴드 솔리드 엄격성:** 비매니폴드 엣지(인접 면 $>2$, 예: 제로-두께
  체커보드 접촉), 핀치 비매니폴드 정점(엣지 연결 면 팬 $>1$), STEP AP214 내보내기 시 탈락하여
  면 자기교차를 유발하는 `TopAbs_INTERNAL` 탄젠트 슬릿 엣지, Parasolid 선형 정밀도
  ($10^{-8}\text{ m} = 10^{-5}\text{ mm}$) 미만의 극소 엣지, 과도한 슬리버 제거로 발생한
  수 마이크론급 커브-곡면 간극이 있으면 `MANIFOLD_SOLID_BREP` 를 솔리드로 결합하지 못하고
  서피스 바디로 강등합니다.
- **OCCT 7.x / CAD Assistant 메싱 엄격성:** 주기 곡면 이음새 pcurve 결함, 느슨한
  `UNCERTAINTY`, 또는 `BRepMesh` 가 단 하나의 면이라도 삼각화하지 못하면 솔리드를
  *Opened* 로 강등합니다.

각 결함 유형은 엄격한 부피·유효성·공차 가드 아래에서 명시적으로 처리합니다.

### 5.1 엄격한 2-매니폴드 힐링, 원추 꼭짓점 평면화 및 Parasolid 정밀도 보장

1. **Boolean 내부 슬릿·초미세 엣지 가드 (`_batch_fuse_safe`, `_fuse_two_safe`).**
   정밀 $\text{fuzzy}=0$ 결합 성공 직후 유효 솔리드($\ge \text{debris\_vol\_tol}$)에 대한 $O(N)$
   외곽 쉘 감사를 통해 `TopAbs_INTERNAL` 엣지와 Parasolid 정밀도 미만 엣지($L < 10^{-5}\text{ mm}$)를
   입력 기준선(`base_int`)과 비교 점검합니다. 기존 입력보다 내부 슬릿이 증가했거나
   sub-Parasolid 엣지가 발생한 경우에만 초정밀 $\text{fuzzy} = 5\times 10^{-5}\text{ mm}$ 또는
   $10^{-4}\text{ mm}$ 로 재시도하며, `BRepCheck` 유효성이 유지되고 결함 지표가 엄격히 감소할
   때만 채택하고 `internal <= base_int` 및 `sub_parasolid == 0` 달성 즉시 중단합니다.
2. **비매니폴드 엣지·정점 힐링 (`_heal_non_manifold_topology`).**
   주기 곡면 분할 직전, `_inspect_manifold_topology`(동일 방향 불일치 `mismatched_ori_edges`
   동시 집계 및 양끝점 직선 거리 $\left\|p_1-p_2\right\| \le L_{\text{arc}}$ 하한 프루닝으로
   폐곡선 원형 엣지(`chord=0`)만 정확 적분하고 긴 엣지의 `BRepGProp` 생략)로 인접 면이
   3개 이상인 비매니폴드 엣지와 인접 면 팬이 2개 이상으로 분리된 핀치 정점을 검출합니다.
   직선(`GeomAbs_Line`) 비매니폴드 엣지는 반경 방향 정렬 **6평면 직사각 용접 바**로 치유해
   구-원통 접선 공차 팽창을 방지하고, 곡선 엣지·핀치 정점은 미세 파이프/구 및 로컬 블록으로
   결합합니다. 엣지 단독 배치 시 중복 정점 모드 반복을 건너뛰고 `validate_shape` 이전에
   위상 사전 거부를 수행하며, 부피 변화 없이($<0.01\%$) 엄격한 2-매니폴드 경계를 복원합니다.
3. **특이 원추 꼭짓점 평면화 (`_truncate_degenerate_cone_apexes`).**
   중심 드릴 팁이나 카운터싱크 꼭짓점처럼 반지름 0인 퇴화 꼭짓점(`GeomAbs_Cone` +
   `BRep_Tool.Degenerated_s`)이 존재하면 SolidWorks/Parasolid에서 축을 지나는 단면 절단 시
   절단 실패가 발생할 수 있습니다. 미세 절두체 절단(통상 약 $0.15\text{ mm}$)으로 특이
   꼭짓점을 깔끔한 평면 캡으로 치환해 단면 절단 안정성을 보장합니다.
4. **정밀도 미만 엣지 정리 및 3D 와이어 자기교차·접선 첨점 치유.**
   주기 곡면 분할과 3D 커브 STEP 정규화 후 `$5\times 10^{-5}\text{ mm}$`(이어서 엄격한 공차
   가드 아래 `$10^{-3}\text{ mm}$`) 미만 비퇴화 엣지를 `_collapse_sub_precision_edges` 로 정리합니다.
   이어서 `_heal_self_intersecting_wires` 가 인접 엣지의 2D pcurve 교차(`Geom2dAPI_InterCurveCurve`)를
   검출해 공유 3D 정점을 0.0이 아닌 보조 교차점으로 스냅하고, `_heal_overlapping_tangent_cusps` 가
   외접 필렛 간 서브마이크론 중첩(`NbSegments() > 0`)으로 무효화된 접선 첨점 위에
   $0.05\text{ mm}$ 국소 용접 블록을 결합해 `BRepCheck` 유효성을 복구합니다.

### 5.2 주기 곡면 분할과 와이어 힐링

완전 회전 원통/원추/토러스는 주기 매개변수 $u\in[0,2\pi]$ 를 가지며, 이음새는
퇴화된 pcurve 로 표현됩니다. 리더가 3D 커브에서 pcurve 를 재구성하면 이음새
와이어가 *부족(lacking)* 하게 보이고 면이 열린 것으로 취급될 수 있습니다.
`ShapeUpgrade_ShapeDivideClosed` 에 분할점 1개를 주면 모든 주기 면이 180° 비주기 면
두 개로 나뉘어 이음새가 실제 경계 엣지가 됩니다. 이어서 `ShapeFix_Shape` 가 다음
설정으로 와이어와 공차를 복구합니다.

```math
\text{precision}=10^{-4},\qquad \text{max tolerance}=10^{-3}.
```

이 변환은 솔리드 수가 유지되고, 껍질 수가 증가하지 않으며, 워터타이트가 유지되고,
부피 변화가 1 % 이내이며, `CheckLacking` 와이어 결함 수가 증가하지 않을 때만
채택됩니다.

### 5.3 pcurve 없는 왕복과 정밀도 클램핑

라이터는 OCCT 가 **3D 커브만** 내보내도록 설정합니다.

```
write.surfacecurve.mode = 0     # pcurve 생략; 리더가 3D 형상에서 재계산
write.precision.mode    = 2     # 사용자 지정 불확실도
write.precision.val     = clamp(avg_tolerance, 1e-5, min(1e-3, 0.5 * min_edge_len))
```

여기서 `avg_tolerance` 는 `ShapeAnalysis_ShapeTolerance` 에서 오며, `min_edge_len` 은
가장 짧은 비퇴화 엣지 길이입니다($0.5\,L_{\min}\ge 10^{-5}$ 일 때 상한 적용). 클램프가
중요합니다. 유도값이 $10^{-2}$ mm 이면 리더가 미세 엣지를 붕괴시키고 모델을 성기게
테셀레이션하며, $0.5\,L_{\min}$ 이하로 제한하면 Parasolid/SolidWorks 가 유효한 짧은 엣지를
붕괴시키는 현상을 방지합니다. 그런 다음 임시 STEP 에서 다시 읽어(`_normalize_via_step_3d_curves`)
메모리 상의 형상이 **외부 뷰어가 보게 될 pcurve 와 공차를 정확히** 갖도록 합니다.
즉 오래된 메모리 pcurve 가 이식성 문제를 가릴 수 없습니다.

### 5.4 메쉬를 막는 슬리버, 핀치 와이어와 클리핑 캡핑

OCCT 의 음영 솔리드 탐색은 뷰어 편차에서 **단 하나의 면이라도** NULL 삼각화를 내면
솔리드를 *Opened* 로 분류합니다. 메싱 감사 전 `_clean_micro_sliver_faces` 가 1-ring 국소
패치 `ShapeFix_FixSmallFace` + `BRepBuilderAPI_Sewing` 으로 0-면적 또는 $10^{-4}\text{ mm}^2$
미만 퇴화 슬리버를 주변 정상 미세 필렛 손상 없이 정밀 제거하고(필요 시 전체 형상 및
`BRepAlgoAPI_Defeaturing` 폴백), `_split_outer_touching_holes` 가 3D 외곽 엣지 `Bnd_Box`
컬링 기반 `_find_outer_touching_hole_faces` 로 탐지한 주기 곡면 외곽 접촉 홀(정밀 `UIso`
자오선 분할) 및 평면 핀치 홀을 일괄 분할하며, `_split_lacking_periodic_faces` 가 잔여
`CheckLacking` 2D 이음새 결함을 해결하고, `_split_thin_two_edge_lenses` 가 2~4엣지 고종횡비
초박형 곡면 크레센트($A / L_{\max} < 0.06\text{ mm}$, 종횡비 $> 80$)의 긴 곡선 엣지를 4분할합니다.

이어서 `_audit_prs_closed_meshing` 이 CAD Assistant 1.6 의 기본 메싱 파라미터
(`Deflection=0.001, Relative=True, Angle=20°, MinSize=0.1 mm, InternalVerticesMode=True,
ControlSurfaceDeflection=True`)를 포함한 편차 프로파일을 재현합니다.

```math
(\text{relative},\ \text{angular}) \in \{(0.001,0.50),\ (0.001,0.35),\ (0.001,20^\circ,\ \text{MinSize}=0.1)\},
\qquad
(\text{absolute},\ \text{angular}) \in \{(0.001,\ldots,0.004)\,L_{\max},\ 0.35\}.
```

모든 프로파일에서 실패한 면이 0개이면 실제 미세 형상을 건드리지 않고 즉시 반환합니다.
실패한 면이 있을 때만 유효성·워터타이트·공동·부피·비매니폴드·최대 엣지 공차 가드 아래에서
기하 오차 0.0 mm 핀치 분할을 우선 적용한 뒤 다섯 단계 복구를 수행합니다.

**Step A — 내접 홀 및 단일 와이어 핀치 허리 분할 (기하 오차 0.0 mm).** 실패한 평면에는
내부 원형 홀이 외곽 경계와 한 점 $p_{\text{pinch}}$ 에서 내접($\mathrm{dist} < 10^{-2}\text{ mm}$)하거나,
단일 외곽 와이어의 마주 보는 호들이 $5$–$250\,\mu\text{m}$ 간격으로 좁게 조여들어
`BRepMesh_IncrementalMesh` 가 `IMeshData_SelfIntersectingWire` 를 내는 경우가 있습니다.
`_split_tangent_pinch_wire_faces` 는 핀치 지점의 동위치 정점을 통합한 뒤
`BRepAlgoAPI_Section` + `BRepFeat_SplitShape` (홀별 순차 폴백 포함)로 접점 방향(기존 정점과
$5\times 10^{-5}\text{ mm}$ 미만으로 스쳐 sub-Parasolid 엣지를 유발하지 않도록 $\pm 15^\circ, \pm 30^\circ$
회전 회피) 또는 최단 비인접 허리를 절단(최대 3회 반복)합니다.

**Step B — 점진적 정밀 슬리버 제거.** 정확한 핀치 분할 후에도 실패 면이 남을 때만
`ShapeFix_FixSmallFace` 를 $(10^{-3},\, 5\times 10^{-3},\, 1.5\times 10^{-2})\text{ mm}$ 순으로
보수적 적용(STEP 왕복 전 사전 거부 포함)하며, 미메싱 면이 줄어들고 최대 엣지 공차가
$\max(1.25\,\tau_{\max},\, 10^{-3}\text{ mm})$ 이내로 유지될 때만 채택합니다.

**Step C — 잔여 극미세 슬리버의 정밀 `Defeaturing`.** 허리 분할 후 고립된
극미세 미메시 슬리버($A < 0.05\text{ mm}^2$)가 남아 있으면 `BRepAlgoAPI_Defeaturing`
으로 제거해 인접 곡면을 정확한 교선으로 연장 결합합니다.

**Step D — 단계적 곡선 엣지 분할 (`n = 2 -> 4 -> 8`).** 남은 실패 면($\le 16$ 비퇴화
엣지)의 곡선 엣지를 동일 3D 커브 위에서 정밀 분할(`_split_edge_exact_subedges`)해
기하 오차 0으로 현 새지타($\delta \approx R\theta^2 / 8$)를 줄입니다.

**Step E — 곡률-폭 적응형 새지타 분할 + 후속 핀치 분할.** 편심 초박형 곡면 크레센트
(성긴 Deflection의 현 편차가 폭 $w$ 를 초과하고 양끝 바늘 첨점이 좁혀진 형상)는
목표 현 길이 $\max(\sqrt{0.5\,R\,w},\, 0.2\text{ mm})$ ($n\in[4,24]$)로 분할한 뒤
최대 2회 핀치 허리 분할을 연달아 수행해 모든 프로파일 미메시 면을 `0` 으로 만듭니다.

### 5.5 생성 후 크로스 커널 감사-치유 루프 및 최종 검증

`_sanitize_for_step_compat` 말미(및 Stage 8 공동 소거가 형상을 변경한 경우)에는
`_verify_and_repair_cross_kernel_solid` 가 `_audit_cross_kernel_solid` 를 통해 OCCT 8.0 / 7.x,
CAD Assistant 1.6, Parasolid 의 모든 불변량(`brep_valid`, `invalid_face_count`,
`mismatched_ori_edges`, `nm_edge_count`, `nm_vert_count`, `internal_edge_count`,
`lacking_wire_count`, `si_wire_count`, `mesh_fail_profiles`, `mesh_bad_faces`,
`sub_parasolid_edge_count`, `micro_face_count`, `outer_touching_hole_faces`)을 일괄 감사하고,
결함 발견 시 우선순위에 따라 외과적 힐러(`_split_outer_touching_holes`, `_reproject_insane_face_pcurves`,
`_repair_wrapping_face_grid`, `_repair_bad_face_orientations`, `_split_lacking_periodic_faces`,
`_heal_non_manifold_topology`, `_heal_self_intersecting_wires`, `_collapse_sub_precision_edges`,
`_clean_micro_sliver_faces`, `_heal_mesh_blocking_faces`)를 순차 호출하여 `defect_key` 가
엄격히 감소할 때만 커밋합니다(`already_normalized` 추적 및 실패 힐러 캐시 포함).

최종적으로 `validate_shape`(`validate_shape_with_analyzer` 기반)가 정밀 B-Rep 지표를 리포트합니다.

- `BRepCheck_Analyzer(..., parallel=True)` 멀티스레드 위상·기하 유효성
- 솔리드/껍질 수(`TopExp_Explorer`)
- 자유 엣지(`ShapeAnalysis_FreeBounds`, 닫힌 와이어 + 열린 와이어)
- 부피/표면적(`BRepGProp`), 바운딩 박스, 해석 곡면 유형 히스토그램

결과가 **유효한 단일 솔리드**라는 조건은 다음과 같습니다.

```math
\text{valid}_{\text{BRep}} \ \wedge\ N_{\text{solid}}=1 \ \wedge\ N_{\text{shell}}=1
\ \wedge\ N_{\text{free edges}}=0 \ \wedge\ V>0 .
```

$N_{\text{shell}} = 1$ 이 "남은 내부 공동 껍질이 없다"의 운영적 정의이고,
$N_{\text{free edges}}=0$ 이 워터타이트 조건입니다.

---

## 6. 프리징 없는 GUI 및 멀티코어 아키텍처

OCCT C++ 호출(STEP 읽기/쓰기, 불리언, `UnifySameDomain`)은 수 초 동안 Python GIL 을
붙잡습니다. 이를 Tk 이벤트 스레드에서 실행하면 `응답 없음` 창이 생깁니다. 따라서 GUI
는 **Tk 프런트 엔드**와 하나 이상의 **상주형 CAD 워커 프로세스**로 분리됩니다.

### 6.1 프로세스와 메시지 모델

프로세스 경계를 넘는 것은 직렬화 가능한 *메타데이터*뿐이며, `TopoDS_Shape` 객체는
워커 메모리에 남습니다.

```mermaid
sequenceDiagram
    participant UI as Tk GUI 프로세스
    participant W as CAD 워커 (spawn)
    UI->>W: (cmd_id, "load_step", {path})
    W-->>UI: ("progress", (cmd_id, f, msg))
    W-->>UI: ("done", (cmd_id, "load_step", parts_meta))
    UI->>W: (cmd_id, "analyze_visibility", {config, overrides})
    W-->>UI: ("done", ...)
    UI->>W: (cmd_id, "simplify", {config, overrides})
    W-->>UI: ("done", ...)
    UI->>W: (cmd_id, "save_result", {output_path, schema})
```

- **생존성(liveness).** GUI 는 40 ms 마다(`after(40, ...)`) 모든 활성 워커의 이벤트 큐를
  폴링하며 절대 블로킹하지 않습니다. 따라서 C++ 실행 시간과 무관하게 최악의 UI 지연은
  폴링 간격 하나입니다.
- **취소.** 공유 취소 이벤트를 굵은 체크포인트(부품별, 시점별, 슬래브별, Fuse 쌍별)에서
  확인합니다. C++ 커널 호출 자체는 중단할 수 없으므로 *Force Stop* 은 활성 워커
  프로세스들을 종료하고 깨끗한 대체 워커를 재시작합니다(`spawn` 컨텍스트). 대신
  메모리의 어셈블리는 사라지고 Single Mode 는 필요 시 다시 로드합니다.
- **크래시 격리.** 워커 종료는 폴링 중에 감지되어 크래시로 보고되고, 워커는 자동으로
  재시작됩니다.
- **모드 격리.** Single Mode 는 전용 워커 1개를, Batch Mode 는 지연 생성되는 워커
  풀(탭을 처음 열 때 첫 슬롯 생성, RUN 시작 시 `batch_workers` 수만큼 추가 확장)을
  각각 소유하므로 긴 배치가 대화형 검사를 막지 않고 각 모드의 메모리 어셈블리도
  유효하게 유지됩니다.

### 6.2 배치 모드 병렬 상태 머신

배치 항목은 `Pending → Running → Done | Failed | Cancelled | Skipped` 로 전이합니다.
최대 $W$ 개의 파일이 독립된 상주 CAD 워커 슬롯(`_WorkerSlot`)에서 동시에 실행되며, 각
워커는 할당된 파일에 대해 동일한 네 단계를 수행합니다. 전체 진행률은 완료된 파일과
실행 중인 모든 슬롯의 진행률을 합산합니다.

```math
p=\frac{n_{\text{done}}+\sum_{s\in\text{active}}\ell_s}{n_{\text{total}}},
\qquad 0 \le \ell_s < 1
```

여기서 $n_{\text{done}}$ 은 완료된 파일 수이고, $\ell_s$ 는 슬롯 $s$ 의 현재 단계 진행
구간 안에서의 완료 비율입니다. 구간은 다음과 같습니다.

| 단계 | 명령 | 구간 |
| :--- | :--- | :---: |
| 로드 | `load_step` | 0.00 – 0.12 |
| 가시성 | `analyze_visibility` | 0.12 – 0.42 |
| 솔리드화 | `simplify` | 0.42 – 0.90 |
| 저장 | `save_result` | 0.90 – 1.00 |

결과는 각 원본 옆에 `<stem>_simplified.step` 으로 저장됩니다. 목적지가 파일별로
계산되므로 서로 다른 폴더의 파일이 섞인 큐에서도 각 결과가 자기 디렉터리에
저장됩니다.

출력이 이미 존재하는 큐 행을 더블클릭하면 설정된 외부 STEP 뷰어(`config.json` 의
`viewer_executable` / `viewer_args`, 없으면 Windows 기본 연결 프로그램)가 실행됩니다.
Single Mode 와 동일한 뷰어 연동을 사용하므로 두 모드가 같은 설정으로 결과를 검토할 수
있습니다.

### 6.3 멀티코어 실행과 스레드 예산 분할

파이프라인은 **프로세스 내부 네이티브/`nogil` 병렬화**(단일 STEP 파일 가속)와
**프로세스 간 파일 단위 병렬화**(GUI Batch Mode 및 CLI `--cli ... -j` 가속 —
`STEPCAFControl_Reader`, `ShapeUpgrade_UnifySameDomain`, `ShapeFix_*`,
`STEPControl_Writer` 처럼 OCCT 내부가 본질적으로 단일 스레드인 구간까지 파일 단위로
병렬화)를 결합합니다.

| 병렬화 계층 | 메커니즘 | 가속 대상 단계 |
| :--- | :--- | :--- |
| OCCT C++ 풀 (`OSD_Parallel`) | `BRepMesh_IncrementalMesh(..., True)`, `BOPAlgo_Options.SetParallelMode_s(True)`, `BRepCheck_Analyzer(..., True)` | 버킷 테셀레이션, Boolean Fuse, Defeaturing, B-Rep 검증 |
| Python `ThreadPoolExecutor` (`nogil`) | 커밋된 BVH 위 동시 `embreex` 쿼리, `cKDTree(workers=-1)` | 가시성 Pass 1 & 2, 코어 3축 스윕 및 26방향 하늘 제거, 아일랜드 최근접 탐색 |
| 멀티프로세스 워커 풀 (`spawn`) | $W$ 개 상주 `CadWorkerClient` 슬롯(GUI Batch) 또는 `ProcessPoolExecutor`(CLI `-j`) | 다중 STEP 파일 전체 파이프라인 |

중첩 병렬화로 인한 스레드 과구독($W \times C$ 스레드의 CPU 캐시 경합)을 막고
워커당 메모리 사용량(대형 어셈블리 기준 약 0.5–2 GB/워커)을 안전하게 유지하기 위해,
논리 코어 수가 $C$ 인 시스템에서 워커 수 $W$ 와 워커당 스레드 예산 $T_{\text{worker}}$
를 다음과 같이 산정합니다(`config.py::resolve_batch_workers`, `threads_per_batch_worker`).

```math
W = \min\!\left(n_{\text{files}},\;
\begin{cases}
\min(w_{\text{cfg}},\ C) & w_{\text{cfg}} > 0,\\[2pt]
\min\!\left(6,\ \max\!\left(1,\ \lfloor C/4 \rfloor\right)\right) & w_{\text{cfg}} = 0\ (\text{Auto}),
\end{cases}\right)
\qquad
T_{\text{worker}} = \max\!\left(1,\ \lfloor C / W \rfloor\right).
```

각 워커는 `configure_occt_parallelism` 으로 OCCT 의 `OSD_ThreadPool.DefaultPool_s().Init(T_worker)`
를 설정하고, Embree `ThreadPoolExecutor` 는 $\min(T_{\text{worker}}, 12)$ 스레드로 제한합니다.
이미 떠 있는 유휴 워커도 배치 시작 전 `"configure_threads"` IPC 명령으로 스레드 예산을
동적 갱신합니다.

---

## 7. PCB Mode: ECAD STEP (Altium / PADS / KiCad) + IDF / PADS ASCII 부품별 단순화

기구 어셈블리(3~5장)는 숨겨진 내부 부품을 제거하고 전체를 1개의 솔리드로 결합합니다. 반면
전자회로 PCB 어셈블리는 **실장된 개별 부품을 유지하되 각 부품을 1개의 Watertight 해석적
솔리드로 단순화하고, 원래 본체 색상과 부품 계층 명칭을 보존하며, IDF(`.bdf`/`.ldf`,
`.brd`/`.pro`/`.lib`, `.emn`/`.emp`) 또는 PADS PowerPCB/Layout ASCII(`.asc`)로
누락 부품만 보완**하는 별도 파이프라인을 사용합니다.

### 7.1 2단계 XCAF 계층 추출 및 프로토타입 캐싱/인스턴싱

Altium Designer에서 내보낸 STEP 파일은 최상위 `PCB` 어셈블리 아래에 다음과 같은 2단계
XCAF 구조를 가집니다.

```text
PCB (최상위 어셈블리)
  ├── occurrence_ref ('856') ──▶ 부품번호 어셈블리 ('U1')
  │     └── model_ref ('855') ──▶ 최하단 부품명칭 ('User Library-CSG324')
  └── occurrence_ref ('646') ──▶ 부품번호 어셈블리 ('J2')
        └── model_ref ('645') ──▶ ... ──▶ 최하단 부품명칭 ('TF31-20S-0_5SH_PRT-215090.PRT')
```

`core/step_io.py::load_pcb_assembly`는 Altium 내부 숫자 ID나 번역기 기본 문자열을 걸러내고
참조 라벨의 **부품번호(`ref_des`)**와 최하위 모델 라벨의 **최하단 부품명칭(`leaf_name`)**을
함께 추출합니다. 동일한 SMD 풋프린트(예: 170개의 `C2012` 커패시터)는 하나의 프로토타입
라벨을 공유하므로, 강체 변환(`TopLoc_Location`)에 불변인 부피·표면적·면 수·면적 가중 RGB
색상을 프로토타입 라벨(`TDF_Tool.Entry_s`) 단위로 캐싱하여 로딩 시간을 크게 단축합니다.

저장 시(`save_colored_assembly_to_step`)에는 동일 규격의 정규화 박스($w \ge d$가 되도록
$\pm 90^\circ$ 정규화) 및 수직 실린더를 `leaf_name` 이름의 단일 XCAF 프로토타입으로 공유하고,
각 인스턴스를 Altium과 동일한 2단계 `RefDes → LeafName` 어셈블리 노드로 배치합니다. 이를
통해 두 단계 명칭과 색상(`AP214`/`AP242`)을 모두 유지하면서 파일 크기를 **약 60~90%** 줄입니다.

### 7.2 PCB 기판 정리, 아트워크 레이어 필터링 및 선택적 비아 홀 디피처링

기판 솔리드는 넓은 XY 투영 면적($A_{xy} \ge 0.35 A_{\max}$), 얇은 평판 두께
($0.25 \le \Delta z \le 6.5\text{ mm}$, 종횡비 $\ge 5$) 및 이름 휴리스틱(`PCB`, `BOARD`,
`FR4`, `SUBSTRATE`)으로 자동 판별합니다. 기판 외곽선·내부 컷아웃·마운팅 홀은 박스화하지
않고 원본을 유지하며, `pcb_min_board_hole_mm` ($d_{\min} > 0$, 기본 $0.8\text{ mm}$) 설정 시
내부 수직 원통면($|\mathbf{a}\cdot\hat{\mathbf{z}}| > 0.95$, 직경 $2r < d_{\min}$)만 일괄
`BRepAlgoAPI_Defeaturing`으로 메우고(`solid_count == 1` 및 $V' \ge 0.98 V$ 검증)
`ShapeUpgrade_UnifySameDomain`으로 동일 평면을 통합합니다.

**비부품 PCB 아트워크/동박/패드/비아 레이어 자동 필터링 (`core/pcb_analyzers.py::_detect_board_artwork_indices`).**
PADS/KiCad 기반 STEP 출력은 기판 전역의 동박(`_copper`), 솔더 패드(`_pad`), 비아(`_via`),
배선(`_trace`), 실크스크린 등을 기판 두께 구간 내부의 단일 다중 바디 컴파운드 그룹으로 내보내는
경우가 많습니다. 이를 일반 실장 부품으로 취급하면 기판 전체를 삼키는 거대 모노리스로 팽창하고
IDF 겹침 판정까지 왜곡됩니다. 따라서 히트싱크 판정·부품 단순화·IDF 풋프린트 추출 직전에,
아트워크 명칭 패턴에 일치하거나(기판 Z 범위 내 희소 충진률) 무명 레이어라도 기하 폴백 조건
(기판 Z 범위 내 $\ge 20$개 산재 서브 바디, 기판 XY 상당 면적 점유, 충진률 $< 0.06$)을 만족하는
비부품 그룹을 단일·다중 적층 보드 환경 모두에서 자동 제거합니다.

### 7.3 수직 벽면 안정화 기반 전체 정점 2D Rotating Calipers OBB

ECAD STEP은 $25^\circ$·$45^\circ$·$115^\circ$ 등으로 회전 실장된 부품의 회전을 XCAF 인스턴스
변환이 아닌 리프 형상 좌표에 직접 구워 넣는 경우가 많습니다. BGA(324볼)나 다핀 커넥터처럼
정점이 많은 부품에서도 일부 정점 절단으로 인한 왜곡이 발생하지 않도록
`core/pcb_simplifier.py::_collect_shape_points`는 `TopExp.MapShapes_s(..., TopAbs_VERTEX)`로
**모든 고유 정점**을 수집(정점이 적은 순수 원통은 곡선 엣지 샘플링 병행)하고, XY 볼록 껍질
(Convex Hull)의 모든 변 방향 $\theta \in [0, \pi/2)$에 대해 최소 면적 직사각형을 구합니다.

```math
\theta^* = \arg\min_{\theta}\;
\bigl(\max_i u_i(\theta) - \min_i u_i(\theta)\bigr)\,
\bigl(\max_i v_i(\theta) - \min_i v_i(\theta)\bigr),
```

여기서 $(u_i, v_i) = (x_i\cos\theta + y_i\sin\theta,\; -x_i\sin\theta + y_i\cos\theta)$입니다.
비대칭 핀이나 모따기 형상에 의해 박스 각도가 틀어지지 않도록 `_dominant_vertical_wall_angle_rad`가
지배적 수직 평면 하우징 벽면 각도를 추출해 `_min_area_rect_2d`에 `preferred_angle_rad` 힌트로
제공합니다. $0^\circ/90^\circ$에서 $1^\circ$ 이내(또는 축정렬 면적의 $1.5\%$ 이내)면 깔끔하게
축정렬로 스냅하고, 임의 각도(예: $25.00^\circ$, $115.00^\circ$)는 오차 없이 그대로 보존합니다.

### 7.4 부품 형상 분류 및 단일 Solid 결합

기판을 제외한 각 실장 부품에 대해(소형 부품 제외 옵션 `pcb_exclude_small_part_mm > 0`이
켜져 있고 OBB 최대 치수 $\max(w, d, h) \le \text{임계값}$이면 제외):

1. **각인·양각 글자 및 로고 제거**: 본체 XY 내부의 상·하면 근처에 존재하는 초소형·초박형
   서브 바디($V < 0.008 V_{\text{main}}$, 최소 치수 $< 0.25\text{ mm}$)를 사전 제거합니다.
2. **원통형 부품(전해콘덴서·원통 캔·원형 인덕터)**: 지배적 원통축 $\hat{\mathbf{a}}$을
   따르는 동축 `GeomAbs_Cylinder` 면적비 $A_{\text{cyl}}/(2\pi r h)$, 반경 경계
   ($r_{\max} \le 1.28 r$), 부피비 $V/(\pi r^2 h) \in [0.55, 1.20]$을 만족하면 정확한
   `BRepPrimAPI_MakeCylinder`(3면)로 치환합니다. 수직 원통 아래에 캔 직경보다 눈에 띄게
   넓은 사각 베이스($\max(w_b, d_b) > 2.16 r$)가 있으면 사각 베이스 박스와 축 방향
   $0.05\text{ mm}$ 중첩 후 1개 Solid로 병합합니다.
3. **다중 바디 IC 칩 및 커넥터(본체 + 냉각판 + 리드/핀 군집)**: 주 본체 외부의 서브 바디를
   주요 블록(냉각판·방열 탭·하우징 shroud, $V \ge 0.12 V_{\text{main}}$)과 리드/핀으로
   분류합니다. 리드는 로컬 OBB 6개 면(`left`/`right`/`front`/`back`/`bottom`/`top`)별
   뱅크로 묶고 넓은 빈 구간은 1D 갭 클러스터링으로 분할한 뒤, 본체 방향으로 $0.06\text{ mm}$
   중첩된 단순 직육면체로 만들어 `BRepAlgoAPI_Fuse` + `ShapeUpgrade_UnifySameDomain`으로
   1개의 Watertight Solid를 생성합니다($V_{\text{fused}} > 1.15\,V_{\text{OBB}}$ 부피 팽창
   가드, fuzzy 재시도 및 단일 OBB 박스 폴백 보장).
4. **스텝형 단일 바디 THT/슈라우드 커넥터 (`_try_simplify_stepped_single_body`)**:
   하나의 단일 솔리드로 출력된 복잡한 커넥터(`XT60`, 핀헤더, 직각 슈라우드 헤더 등:
   $\max\text{dim} \ge 5\text{ mm}$, $h \ge 3\text{ mm}$, $\text{fill} < 0.48$, 면 수
   $> \text{preserve\_simple\_max\_faces}$)는 로컬 OBB 좌표계에서 면 풋프린트 분포를
   기준으로 Z축 2~4단 계단식 프리즘으로 분할하고, 결합 부피가 $0.90\,V_{\text{OBB}}$ 미만으로
   줄어들 때 1개의 Watertight `connector_fused` 솔리드로 통합합니다.
5. **소형 SMD 및 일반 부품**: $\max(w, d, h) \le \text{pcb\_small\_part\_box\_mm}$인 컴팩트
   부품은 정규화 OBB 단일 직육면체(6면)로 바로 단순화합니다.

### 7.5 대표 본체 색상 추출 및 최소 명도 자동 보정

가장 큰 부피의 본체 Solid 면들 중 극소 마킹 면(최대 면의 $0.5\%$ 미만)을 제외한 면적 가중
최빈 RGB를 대표 색상으로 선택합니다. 검은색 IC·커넥터 하우징(`(0, 0, 0)` 등)은 CAD 뷰어에서
음영과 모서리가 보이지 않아 식별이 불편하므로, `_ensure_min_brightness`가 ITU-R BT.709 휘도
하한 $L_{\min} = \text{pcb\_min\_color\_brightness}$(기본 $0.12$, OCCT 선형 RGB 기준)를
적용합니다.

```math
L = 0.2126\,R + 0.7152\,G + 0.0722\,B.
```

$L < L_{\min}$인 경우 무채색 검정은 읽기 편한 다크 차콜 $(L_{\min}, L_{\min}, L_{\min})$로
보정하고, 유채색 어두운 색상은 색조를 유지한 채 $L_{\min}/L$ 배율로 밝기를 끌어올립니다
(채널이 $1.0$을 초과하는 고채도 색상은 클리핑 없이 부드럽게 선형 보간).

### 7.6 IDF (`.bdf`/`.ldf`, `.brd`/`.pro`/`.lib`, `.emn`/`.emp`) 및 PADS ASCII (`.asc`) 정합과 비(非)대체 보완

`core/idf_parser.py`는 IDF 2.0/3.0 보드(`.bdf`/`.brd`/`.emn`) 및 라이브러리(`.ldf`/`.pro`/`.emp`)
파일(`MM` / `THOU` $\times 0.0254$, 따옴표 문자열, 원호, $360^\circ$ 원형 풋프린트, 회전된 `.emp`
폴리곤 2D OBB 복원)을 파싱하며, PADS PowerPCB/Layout ASCII(`.asc`) 파일은 `core/pads_asc_parser.py`로
처리합니다(`BASIC`/`METRIC`/`MILS`/`INCHES` 단위, 해석적 원호 기판 외곽선·원형/다각 컷아웃,
스택업 두께, `Geometry.Height`, `*PARTDECAL*` 풋프린트, 패드스택 드릴 홀, PADS 하면 미러링
$\text{Mirror}_X(R(\theta)\mathbf{p}) = R(-\theta)\text{Mirror}_X(\mathbf{p})$ 지원). 또한
`find_matching_idf_files`는 STEP 파일명의 `_3D` 접미사를 자동 제거하여 `BOARD_3D.step`과
`BOARD.emn`/`.emp` 또는 `BOARD.asc`를 자동 매칭합니다.

STEP 기판과 IDF/ASC 외곽선을 $90^\circ$ 단위 후보 회전으로 정렬한 뒤, 매칭된 STEP 부품 중심점의
중앙값 잔차(median residual)로 `(dx, dy)`를 정밀 보정($0.05\text{ mm}$ 미만은 정확한 `0.0` 스냅)합니다.
`BOTTOM` 면 부품은 회전 전 $X$ 미러링을 적용해 기판 하단 `board_z_bottom - z_offset` 아래로 돌출시킵니다.

이미 STEP에 존재하는 부품의 오염·대체를 원천 차단하기 위해, **대소문자 무시 `RefDes` 정확
일치**를 1순위로 대조하고 동일 면 XY 겹침($\text{IoU}_{\min} \ge 0.30$)을 보조 확인합니다.
STEP에 이미 존재하는 부품(소형 제외 옵션으로 사용자가 의도적으로 제외한 부품 포함)은 절대
덮어쓰거나 재추가하지 않으며, 높이 0인 `HOLE`/`FIDUCIAL` 항목뿐 아니라 IDF 변환기가 임의 높이를
부여한 마운팅 홀 풋프린트(예: `HOLE__3.7MM_X_5.5MM`)가 `.DRILLED_HOLES`($d \ge 1.5\text{ mm}$,
거리 $\le 0.5\text{ mm}$) 위에 직접 겹치는 경우도 자동 제외하여 실제로 STEP에서 누락된 부품만
회전 직육면체 Solid로 보완합니다.

---

## 8. 복잡도와 파라미터 가이드

$P$ = 부품 수, $F$ = 전체 면 수, $T$ = 전체 삼각형 수, $n_v$ = 시점 수,
$m$ = 격자 해상도, $B\le P$ = 경계 부품 수, $n_s$ = 부품당 샘플 수,
$K$ = 샘플당 광선 수, $R_{\text{grid}}$ = 코어 격자 해상도라 하겠습니다.

| 단계 | 비용 |
| :--- | :--- |
| XCAF 파싱 + 계층 | $O(P\,F)$ |
| 테셀레이션 | $O(T)$ |
| Pass 1 광선 | $O\!\left(n_v\,m^2\left(\log T + k\right)\right)$ |
| Pass 2 광선 | $O\!\left(B\,n_s\,K\log T\right)$ |
| 코어 격자 + EDT | $O\!\left(R_{\text{grid}}^3\right)$ (120에서 ≈1.7 M 복셀) |
| 코어 하늘 제거 | $O\!\left(26\,N_{\text{uncertain}}\log T\right)$ |
| 불리언 | 면 수에 대해 초선형; 대형 하우징에서 지배적 비용 |

**가시성 파라미터 선택.** $n_v$ 개의 균등 시점과 $m\times m$ 원판 격자에서 시점당
샘플링 입체각은 $\approx 4\pi/n_v$ 이고, 시점당 광선 수는 $\approx \tfrac{\pi}{4}m^2$
입니다. 대표 설정은 다음과 같습니다.

| 프리셋 | 시점 | 격자 | 용도 |
| :--- | :---: | :---: | :--- |
| Fast | 26 | 112 | 빠른 반복, 명확한 형상 |
| Standard | 64 | 160 | 속도·정밀도 균형 |
| Fine | 162 | 200 | **기본값**; 얇은 리브, 소형 볼트, 리세스 캐리어 부품 |

격자 간격 $s$ 를 절반으로 줄이면 광선 수는 4배가 되지만 Cauchy 추정에 쓰이는 발자국
면적도 1/4 이 됩니다. 두 추정기가 함께 수렴하므로 *비율*은 안정적이고 노이즈 바닥만
낮아집니다.

**솔리드화 파라미터 선택.**

| 파라미터 | 기본값 | 효과 |
| :--- | :---: | :--- |
| `core_bridge_gap_mm` | 3.5 | 부품 간 간극을 ≈ $2g$ 까지 닫음 |
| `core_inset_mm` | 2.0 | 외관 곡면으로부터 최소 거리 |
| `core_grid_resolution` | 120 | 복셀 해상도; 정확도 대 메모리 |
| `max_island_gap_mm` | 3.0 | 추가할 수 있는 핀의 최대 길이 |
| `remove_small_holes` / `max_hole_diameter` | off / 10 mm | 선택적 외관 디피처링 |
| `unify_same_domain` | on | 면 압축, 가드 적용 |
| `keep_largest_only` | on | 브리지 불가 아일랜드를 컴파운드 대신 폐기 |
| `step_schema` | AP214 | AP214 / AP242 / AP203 |
| `batch_workers` / CLI `-j` | 0 (Auto) | Batch / PCB Mode / 다중 파일 CLI 동시 CAD 워커 수 (`0` = 자동 최대 6, 워커별 스레드 예산 분할) |

**PCB Mode 파라미터 선택.**

| 파라미터 | 기본값 | 효과 |
| :--- | :---: | :--- |
| `pcb_min_board_hole_mm` | 0.8 mm | 이 직경 미만의 기판 수직 비아 홀 자동 삭제 (`0` = 모든 홀 유지) |
| `pcb_exclude_small_part_mm` | 0.0 mm | OBB 최대 치수가 이 값 이하인 소형 부품 제외 (`0` = 모두 유지) |
| `pcb_min_color_brightness` | 0.12 | 어두운/검은 부품의 선형 RGB 최소 휘도 하한 (`0` = 비활성) |
| `pcb_detect_cylinders` / `pcb_cylinder_circularity_min` | on / 0.80 | 전해콘덴서·원통 캔 등을 정확한 실린더로 단순화 |
| `pcb_simplify_leads` | on | IC·커넥터 리드/핀 배열을 측면 뱅크 직육면체로 묶어 본체·냉각판과 결합 |
| `pcb_remove_text_features` | on | 본체 표면의 미세 각인/양각 글자·로고 바디 제거 |
| `pcb_small_part_box_mm` | 4.0 mm | 컴팩트 SMD 부품을 단일 정규화 OBB 직육면체로 직결 단순화 |
| `pcb_preserve_colors` | on | `AP214`/`AP242` XCAF STEP에 부품 대표 RGB 색상 보존 |
| `pcb_use_idf_supplement` | on | 동명 IDF(`.bdf`/`.ldf`, `.brd`/`.pro`/`.lib`, `.emn`/`.emp`) 또는 PADS `.asc` 대조 후 STEP 누락 부품만 직육면체 보완 |

안전 여백과 격자 피치는 결합되어 있습니다. 코드는
$\text{inset} \ge 2.2h$ 를 강제하고(내벽 용접은 외부 공기로부터 $\ge 1.6h$ 유지) 격자가
거칠수록 보호 셸이 자동으로 넓어집니다. 벽 두께가 여백보다 얇으면 그 벽 내부에서는 코어가
생성되지 않습니다. 외관 곡면을 가로지를 위험이 있으므로 이는 의도된 동작입니다.

---

## 9. 가정과 한계

- **워터타이트 B-Rep 입력.** 입력 솔리드는 닫혀 있고 매니폴드라고 가정합니다. 열린
  껍질은 솔리드로 승격할 수 있지만 둘러싸인 부피가 정의되지 않으므로, 결과는 조용히
  채택되지 않고 경고와 함께 보고됩니다.
- **"외관"은 "적어도 한 방향에서 보임"을 의미합니다.** 분류는 유한한 시점 집합에 대한
  가시성 검사입니다. 아주 좁은 슬릿을 통해서만 보이는 부품은 과소 샘플링될 수 있으니,
  시점/격자를 늘리거나 수동으로 Keep 하십시오.
- **Cauchy 추정기는 방향 등방성을 가정합니다.** 강하게 비볼록한 부품에서는 근사값일
  뿐이며, 그래서 보수적 `min()` 과 Pass 2 가 존재합니다.
- **밀폐된 공동만 채워집니다.** 열린 보어, 슬롯, 창은 공기가 남습니다. 격자 경계에서
  시작한 플러드 필이 그곳까지 도달하기 때문입니다. 이런 개구부를 막는 것은 별도의
  선택적 디피처링(`remove_small_holes`)입니다.
- **복셀 피치보다 좁은 개구부는 새거나 막히는 방식이 불규칙할 수 있습니다.** 26방향
  하늘 검사와 1복셀 제거 팽창이 안전 여백 역할을 합니다.
- **탄젠트/근접 일치 면이 B-Rep 불리언의 난제입니다.** 부피 가드가 손실을 감지하지만
  임의의 공차 병리를 복구할 수는 없습니다. 실패한 부품은 건너뛰고 보고합니다.
- **단위와 스케일.** 부피는 mm³, 거리는 mm 로 취급하며 STEP 단위는 내보낼 때
  보존됩니다. 미터 단위로 모델링한 파일도 실행되지만, mm 기준 기본값(여백, 브리지
  간극, 홀 직경)의 의미가 달라집니다.
- **STEP 이식성은 경험적입니다.** 정규화는 OCCT 7.x/8.x, SolidWorks, eDrawings,
  FreeCAD, CAD Assistant 를 목표로 합니다. 특수 곡면 유형이나 벤더 확장은 여전히
  별도 힐링이 필요할 수 있습니다.

---

## 10. 참고문헌

1. OpenCASCADE Technology — *Modeling Algorithms*, *Data Exchange*, `BRepGProp`,
   `BRepAlgoAPI`, `ShapeFix`, `ShapeUpgrade` 문서.
2. Intel Embree — 고성능 광선 추적 커널; `trimesh` 광선 인터섹터.
3. Cauchy 표면적 공식 — 볼록체의 평균 투영 면적은 표면적의 1/4 (적분 기하학).
4. M. Marques, C. Bouville, *Spherical Fibonacci point sets for illumination integrals*
   (저불일치 구면 샘플링).
5. R. Saff, A. Kuijlaars, *Distributing many points on a sphere* (황금각 나선).
6. P. Felzenszwalb, D. Huttenlocher, *Distance transforms of sampled functions*
   (격자에서의 정확한 EDT).
7. scikit-image — `find_contours` (marching squares) 및 `approximate_polygon`
   (Douglas–Peucker).
8. ISO 10303-21 / AP214 / AP242 — STEP 파일 구조와 응용 프로토콜.
