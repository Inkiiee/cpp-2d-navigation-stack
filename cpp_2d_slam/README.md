# 2D SLAM Architecture

## 개요

현재 소스는 ROS2에서 받은 라이다/오도메트리/IMU 데이터를 Qt 기반 UI와 연결해서, 
실시간 스캔 매칭 기반 위치 추정과 간단한 pose graph 최적화를 수행하는 2D SLAM 구조다.

전체 흐름은 아래와 같다.

1. `Bridge`가 ROS2 센서 데이터를 Qt signal로 전달한다.
2. `ScanMatchBackend`가 오도메트리 적분과 스캔 매칭으로 현재 pose를 추정한다.
3. 일정 프레임마다 local map을 submap으로 저장하고 pose graph에 노드를 추가한다.
4. `LoopDetecter`가 과거 submap과 현재 submap을 비교해 loop closure를 찾는다.
5. loop edge가 누적되면 pose graph 최적화를 수행한다.
6. 최적화 결과가 들어오면 world map을 다시 구성한다.
7. `Painter`가 world map, 현재 scan, trajectory를 그린다.


## 프로젝트 구조

```
cpp_2d_slam/
├── CMakeLists.txt
├── package.xml
├── readMe.md
├── include/
│   ├── bridge.h                          # ROS2 ↔ Qt 브리지
│   ├── painter.h                         # Qt 시각화 위젯
│   ├── shared_mem.h                      # Painter가 표시하는 속도·방향 값
│   ├── nanoflann.h                       # 헤더온리 KDTree 라이브러리
│   ├── slam/
│   │   ├── slam.h                        # SlamSystem 오케스트레이터
│   │   ├── scan_match_backend.h          # 온라인 스캔 매칭 + 맵 관리
│   │   ├── loop_detecter.h               # 루프 클로저 탐지
│   │   └── base/
│   │       ├── slam_basic.h              # 공통 타입 (Point, PointCloud, PairHash, RobotBasePose)
│   │       ├── scan_match.h              # ICP/NDT/CSM 스캔 매칭 알고리즘 + CloudTree 헬퍼
│   │       ├── map_backend.h             # Occupancy grid map
│   │       └── my_pose_graph.h           # Pose graph + 최적화
│   └── cpp_2d_slam/
│       ├── ros_publisher_node.hpp        # SLAM 프로세스의 유일한 ROS 노드(cpp_2d_slam): 발행·파라미터
│       ├── ros_subscriber_node.hpp       # 공용 노드에 구독을 붙이는 CRTP 도우미
│       ├── sensor_receive_node.hpp       # LaserScan 구독
│       ├── odom_receive_node.hpp         # Odometry 구독
│       ├── imu_receive_node.hpp          # IMU 구독
│       └── teleopt.hpp                   # 키보드 텔레옵(예전 실험 코드, 빌드 제외)
└── src/
    ├── main.cpp                          # 진입점: ROS2/Qt 초기화, 쓰레드 생성
    ├── bridge.cpp                        # 센서 데이터 변환 + deskew
    ├── painter.cpp                       # 시각화 렌더링 + worldToPixel 헬퍼
    ├── slam/
    │   ├── slam.cpp                      # 시스템 조립, signal-slot 연결, rebuildMap
    │   ├── scan_match_backend.cpp        # lidarUpdate 파이프라인
    │   ├── loop_detecter.cpp             # 루프 탐지 + 최적화 트리거
    │   └── base/
    │       ├── slam_basic.cpp            # 좌표 변환 유틸 (normalizeAngle 등)
    │       ├── scan_match.cpp            # 매칭 알고리즘 구현 (CloudTree RAII 사용)
    │       ├── map_backend.cpp           # occupancy map + Bresenham ray tracing
    │       └── my_pose_graph.cpp         # g2o/fallback pose graph 최적화
    └── cpp_2d_slam/
        ├── sensor_receive_node.cpp       # LaserScan 수신 → Bridge 전달
        ├── odom_receive_node.cpp         # Odometry 수신 → Bridge 전달
        ├── imu_receive_node.cpp          # IMU 수신 → Bridge 전달
        └── teleopt.cpp                   # 키보드 텔레옵(예전 실험 코드, 빌드 제외)
```


## 아키텍처 다이어그램

### 전체 시스템 데이터 흐름

```mermaid
graph LR
    subgraph ROS2 Nodes
        LS[LaserScan]
        OL[OdomLoader]
        IL[ImuLoader]
    end

    subgraph Qt Threads
        B[Bridge]
        SMB[ScanMatchBackend]
        LD[LoopDetecter]
        MR[MapRebuildWorker]
        P[Painter]
    end

    LS -- /scan --> B
    LS -- /scan_deskewed PointCloud2 --> LC[Local Controller]
    OL -- /odom --> B
    IL -- /imu --> B

    B -- scanDataReceived --> SMB
    B -- odomDataReceived --> SMB

    SMB -- predictedPose --> P
    SMB -- scanUpdated --> P
    SMB -- subMapUpdated --> LD
    SMB -- rebuildMapRequested --> MR

    LD -- optimizedPoseUpdated --> SMB
    SMB -- poseCorrectionApplied --> LD
    MR -- rebuildMap --> SMB
```

### 클래스 상속 구조

```mermaid
classDiagram
    class RosSubscriberNode~MsgType, Derived~ {
        #Node node_
        #Subscription sub_
        #CallbackGroup sub_cb_group_
        #Bridge* bridge_
        +RosSubscriberNode(Bridge*, string, string)
    }

    class LaserScan {
        +received(LaserScan::UniquePtr)
    }
    class OdomLoader {
        +received(Odometry::UniquePtr)
    }
    class ImuLoader {
        +received(Imu::UniquePtr)
    }

    RosSubscriberNode <|-- LaserScan
    RosSubscriberNode <|-- OdomLoader
    RosSubscriberNode <|-- ImuLoader

    class ScanMatcher {
        -CloudTree
        -buildKDTree()
        -knnSearch()
        +runICP()
        +runGauseNewtonICP()
        +runGauseNewtonICP2()
        +runNDT()
        +runCSM()
    }

    class CloudTree {
        +PointCloud cloud
        +KDTree* tree
        +CloudTree(vector, vector)
        +~CloudTree()
    }

    ScanMatcher *-- CloudTree
```

### 스캔 매칭 파이프라인 (lidarUpdate)

```mermaid
flowchart TD
    A[scan 수신] --> A2[latest-value mailbox 덮어쓰기]
    A2 --> A3[backend 작업 최대 1개 예약]
    A3 --> B{이동량 충분?}
    B -- No --> C[local_map에 누적만]
    B -- Yes --> D[reference map 구성]
    D --> E{CSM 필요?}
    E -- Yes --> F[LUT 빌드 + CSM]
    F --> G[NDT 정밀 보정]
    E -- No --> G2[NDT만 수행]
    G --> H{점프 제한}
    G2 --> H
    H --> I[pose 갱신]
    I --> J[local_map 누적]
    J --> K{submap 주기?}
    K -- Yes --> L[submap 저장 + pose graph 갱신]
    K -- No --> M[emit predictedPose]
    L --> M
```

### 루프 클로저 + 최적화 파이프라인

```mermaid
flowchart TD
    A[subMapUpdated] --> B{index 충분?}
    B -- No --> Z[종료]
    B -- Yes --> C[가까운 pose 후보 탐색]
    C --> D{후보 있음?}
    D -- No --> Z
    D -- Yes --> E[거리순 정렬 + 상위 N개]
    E --> F[초기 score 검증]
    F -- 낮음 --> G[다음 후보]
    F -- 통과 --> H[CSM + NDT 정밀 매칭]
    H --> I{RMSE < 0.30 AND score > 0.35 AND inlier > 0.35?}
    I -- No --> G
    I -- Yes --> J[loop edge 추가]
    J --> K{누적 edge >= 2?}
    K -- No --> Z
    K -- Yes --> P{앞선 보정 반영됨?}
    P -- No --> Q[edge 보류, poseCorrectionApplied 때 최적화]
    P -- Yes --> L[loopOptimize]
    L --> M[마지막 최적화 노드 anchor의 전/후로 delta 계산]
    M --> N[emit optimizedPoseUpdated]
```

`loopOptimize`는 최적화할 노드 수와 마지막 노드(anchor)의 전/후 포즈를 pose graph
lock 안에서 정한다. 최적화 중에는 `addPose`가 기다리므로 anchor 뒤의 노드는 모두
최적화 뒤 보정 전 좌표계로 추가된 노드이고, `poseOptimized`는 그 노드들과 현재
포즈에만 delta를 적용한다. backend가 보정을 반영하고 `poseCorrectionApplied`를 보내기
전에는 다음 최적화를 미룬다. 겹치면 앞선 delta가 이미 최적화된 노드에 한 번 더
적용되기 때문이다.

<img width="887" height="823" alt="슬램" src="https://github.com/user-attachments/assets/df08429a-0dd7-406e-8b4c-fc563d1885f6" />

## 주요 클래스 역할

### 1. `ScanMatchBackend`

핵심 온라인 추정기다.

- 입력
	- 라이다 scan: `lidarUpdate`
	- odom: `odomUpdate`
	- 최적화 결과 delta: `poseOptimized`
- 내부 상태
	- `map_x`, `map_y`, `map_theta`: 현재 추정 pose
	- `odom_x`, `odom_y`, `odom_theta`: 마지막 odom 상태
	- `world_map`: 누적 occupancy map
	- `local_map`: 최근 scan들을 쌓는 임시 map
	- `sub_maps`: local map을 잘라 저장한 submap 목록
	- `pose_graph`: submap pose들의 그래프

역할은 크게 3가지다.

1. odom 기반 prediction
2. scan matching 기반 correction
3. submap 생성 및 pose graph 갱신

#### `odomUpdate`

odom 변화량을 계산해 현재 `map_*` pose에 반영한다.

- `change_x`, `change_y`, `change_theta`를 계산
- odom 기준 변화량을 현재 map 기준으로 투영
- 결과를 `map_x`, `map_y`, `map_theta`에 누적

즉, scan matching 전의 초기값 생성기 역할이다. 차이만 더하므로 map 포즈는 항상
`map→odom ∘ (마지막으로 받은 odom)`이고, 같은 식을 `poseAtOdom`으로 스캔 시각 정렬에도 쓴다.

#### `lidarUpdate`

센서 producer에서 호출되는 `lidarUpdate`는 스캔을 latest-value mailbox에 복사하고 backend 작업을 예약하는 역할만 한다. 이미 작업이 예약되었거나 실행 중이면 새 스캔은 pending 값을 덮어쓴다. 따라서 pending scan은 최대 1개이며, Qt event queue에는 스캔마다 무거운 매칭 작업이 추가되지 않는다.

실제 메인 파이프라인은 backend thread의 `processLatestScan`과 `processScan`에서 실행된다.

매칭 전에 스캔을 `scan_voxel_size`(기본 0.025 m) 격자로 다운샘플한다(격자마다 점들의 평균 1개,
`downsampleScan`). 가까운 벽에 몰린 점이 CSM 점수와 NDT 비용을 지배하지 않게 하고 점 수를 줄인다.
격자가 맵 해상도(0.05 m)의 절반이라 점유 갱신에 쓰이는 셀은 거의 그대로다. 0이면 하지 않는다.

스캔은 종료 시각(`Bridge::scanEndStamp`, deskew 기준 시각)과 함께 mailbox에 들어간다.
`processLatestScan`은 매칭 전에 `alignPoseToScanTime`으로 예측 포즈를 그 시각에 맞춘다.
`map_*`/`odom_*`는 backend가 마지막으로 처리한 odom 이벤트 기준이라, 일찍 예약된 처리
이벤트에 최신 스캔이 담기면 스캔 시각과 backend 지연만큼 어긋나기 때문이다.
map→odom은 그대로 두고 odom 자세만 Bridge odom 기록에서 보간한 스캔 시각 자세로 바꾸므로,
예측·매칭 결과·그래프 노드와 오도메트리 엣지·재위치 추정이 모두 스캔 시각 기준이 된다.
이후 도착하는 odom 이벤트는 차이만 더하므로 최신 odom 기준으로 자연히 돌아온다.
스캔 시각 근처 odom이 없으면(`kMaxPoseExtrapolation` 밖) 예전처럼 마지막 odom 기준으로 예측한다.

1. 일정 프레임마다 `local_map`을 submap으로 승격
2. 승격 직전 월드 좌표의 점들을 `world_map`에 반영
3. submap 저장 시에는 현재 pose inverse를 적용해서 local 좌표계로 변환
4. 최근 local map + 주변 world map 점들을 합쳐 reference map 생성
5. 필요시 CSM 후 NDT, 아니면 NDT만 수행
6. RMSE, inlier ratio, CSM 평균 score로 매칭 품질 검증
7. 품질과 odom prediction 차이에 따라 scan correction을 최대 35%만 적용
8. 융합 pose로 현재 scan을 world 좌표로 변환해서 `local_map`에 누적

#### scan matching 정책

현재 구현은 매 프레임 CSM을 돌리지 않는다.

- 이동량이 충분히 크거나 reference map 변경으로 `force_csm_`이 설정되면 `CSM -> NDT`
- 그렇지 않으면 `NDT`만 수행

의도는 다음과 같다.

- CSM: 넓은 범위 coarse search
- NDT: 주변에서 fine alignment
- odom prior: CSM 후보가 odom prediction에서 멀수록 점수 감점
- quality gate: 품질이 낮은 매칭 결과는 적용하지 않음
- correction fusion: 품질이 좋아도 odom 65% 이상을 유지
- 자주 CSM을 호출하지 않아서 속도를 아낌

#### LOST 및 전역 재위치추정

낮은 overlap이나 낮은 매칭 품질만으로는 `LOST`로 전환하지 않는다. 이 경우 scan correction만
건너뛰고 odometry pose로 매핑을 계속한다. 충분한 대응점이 있는 scan match가 odometry와 크게
충돌하는 상황이 3회 연속 확인될 때만 backend가 `TRACKING`에서 `LOST`로 전환한다.

- `LOST`와 `RELOCALIZING` 동안에는 잘못된 위치로 map이 오염되지 않도록 `local_map` 갱신을 중지한다.
- 누적된 static `world_map` 전체와 과거 pose graph node를 이용해 위치와 방향 후보를 탐색한다.
  맵 점군과 맵 크기의 LUT는 `world_map.revision()`이 바뀌었을 때만 다시 만들고(`ScanRelocalizer::setMap`),
  재측위 시도마다(3 스캔마다) 새로 할당하지 않는다.
- 반복 구조에서 비슷한 후보가 둘 이상 나오면 score margin 검사를 통해 복구를 거부한다.
- 서로 다른 두 scan이 일관된 `map -> odom` 변환을 만들 때만 pose를 재설정한다.
- 복구가 확정되면 local map과 reference cache를 초기화하고 `TRACKING`으로 돌아간다.

관련 로그는 `Localization LOST`, `Relocalization candidate`,
`Relocalization confirmed` 문자열로 확인할 수 있다. 충분한 static map이 아직 생성되지 않았거나
환경이 완전히 대칭이면 안전을 위해 후보를 선택하지 않는다.


### 2. `LoopDetecter`

submap 간 loop closure 후보를 찾고, 검증되면 pose graph에 loop edge를 추가한다.

동작 순서는 아래와 같다.

1. 현재 submap index가 충분히 커졌는지 확인
2. 과거 pose 중 현재 위치와 가까운 것만 candidate로 선택
3. 거리순으로 정렬 후 일부 후보만 refine
4. 현재 submap과 과거 submap 사이의 초기 상대 pose를 계산
5. 초기 평균 score가 낮으면 탈락
6. `CSM -> NDT`로 상대 변환 정밀화
7. RMSE, 평균 score, inlier ratio를 모두 만족하면 loop edge 등록
8. loop edge가 일정 개수 이상이면 `pose_graph->loopOptimize()` 실행

현재 정책상 loop edge를 찾을 때마다 바로 최적화하지 않고,
`pending_loop_edges_`를 모아 일정 횟수마다 최적화한다.

이 구조는 불필요한 최적화 빈도를 줄이기 위한 것이다.


### 3. `PoseGraph`

submap pose 히스토리와 edge를 저장한다.

- node: 각 submap의 global pose
- odom edge: raw odometry에서 계산한 연속 submap 간 상대 이동
- loop edge: 매칭 품질에 따라 information을 조절하는 robust 제약

#### 최적화 경로

`CPP_2D_SLAM_HAS_G2O`가 켜져 있으면 g2o 경로를 사용한다.

- 현재는 `OptimizationAlgorithmLevenberg`
- linear solver는 `LinearSolverEigen`

g2o가 없으면 fallback으로 Eigen sparse solver를 사용한다.

- `Eigen::SparseMatrix<double>`로 Hessian 구성
- `Eigen::SimplicialLDLT`로 해를 계산

이전 dense `MatrixXd + LDLT`보다 현재 fallback이 훨씬 낫다.
pose 수가 늘어날수록 메모리와 계산량 차이가 크게 난다.


### 4. `MapBackend`

occupancy map 역할을 한다.

- 내부 저장소는 32×32 셀을 연속 배열로 묶은 타일(`Tile`)의 해시맵이다. 셀은 `hit`, `miss`
  (각 1바이트, 상한 20)만 갖고 위치는 키에서 계산한다(`gx * resolution`). 셀마다 해시 노드와
  좌표를 두던 방식(셀당 약 70 B)보다 수십 배 작다(셀당 2 B + 타일 오버헤드).
- `getAdjacentPos*`는 반경에 걸친 타일만 보므로 비용이 맵 전체가 아니라 반경 크기에 비례한다.
- 출력 순서는 타일 (y, x) 오름차순, 타일 안은 행 우선으로 정해져 있어 같은 내용이면 결과도 같다.
- `revision()`은 내용이 바뀔 때마다 새 값이 된다. Painter의 다시 그리기와 재측위 LUT 캐시가
  이 값이 바뀌었을 때만 맵을 다시 읽는다.
- `updateOccupancyMap`은 ray 기반 free-space marking까지 수행한다.

현재 map 처리 방식은 아래와 같다.

- scan endpoint는 hit 증가
- sensor에서 endpoint까지 ray tracing하며 free cell miss 증가
- hit/miss 비율이 일정 이상이면 static cell로 간주
- scan matching reference는 주로 static cell만 사용

즉, 단순 point cloud 누적이 아니라 occupancy 기반의 안정화된 map을 만들려는 구조다.


### 5. `Painter`

Qt 위젯 기반 디버그 시각화 계층이다.

그리는 요소는 3개다.

- `world_pixmap`: world map
- `lader_pixmap`: 최근 scan
- `pixmap`: trajectory 및 현재 heading

현재 `predictedPoseUpdate`가 들어올 때마다

1. world map 다시 그림 (5 프레임마다, 그리고 world map `revision()`이 바뀌었을 때만 공유 락을 잡고 복사)
2. trajectory 그림
3. 현재 로봇 방향 화살표 그림

을 수행한다.


## 쓰레드 구조

ROS 쪽은 노드 하나(`cpp_2d_slam`, `RosPublisherNode`)에 모든 구독·발행·파라미터가 있다.
구독(`LaserScan`, `OdomLoader`, `ImuLoader`, `PlanPathSubscriber`)은 이 노드에 붙는 도우미이고
구독마다 상호배제 콜백 그룹을 따로 둔다. `MultiThreadedExecutor`로 돌리므로 스캔 deskew가
도는 동안에도 odom/IMU 콜백이 막히지 않는다. Bridge의 odom·자이로 기록은 `pose_mutex_`로
보호하고, deskew는 스캔 한 장의 빔 자세를 lock 한 번으로 뽑는다. 파라미터 YAML은 섹션 하나
(`cpp_2d_slam:`)면 되고, launch에서 `name=`으로 이름을 바꿔도 겹칠 노드가 없다.

LiDAR가 로봇 자신을 찍으면 `body_filter_radius`(m, `robot_frame` 원점 기준, 기본 0 = 끔) 안의
점을 deskew 전에 버린다. 그런 점은 로봇과 함께 움직여 맵에 궤적 모양 잡음을 남긴다.

Qt 쪽은 `QThread`를 분리해서 사용한다.

- backend thread: `ScanMatchBackend`
- loop thread: `LoopDetecter`
- map rebuild thread: `MapRebuildWorker`
- GUI thread: `Painter`

중요한 점은 `world_map`, `sub_maps`, `pose_graph`, `map_x/y/theta` 일부 상태가 여러 쓰레드에서 공유된다는 점이다.

그래서 현재 핵심 공유 데이터는 `shared_data_mutex_`로 보호한다.

### 현재 lock이 필요한 영역

- `world_map.updateOccupancyMap`
- `world_map.getAdjacentPos`
- `pose_graph` 접근
- `sub_maps` 접근
- `rebuildMap` 중 world map 전체 재구성
- `Painter`에서 world map / pose history 읽기

최근 수정으로 다음 문제는 이미 반영되어 있다.

1. `world_map.updateOccupancyMap`를 mutex 밖에서 호출하던 경쟁 상태 수정
2. `Painter`가 world map/pose graph를 락 없이 읽던 경쟁 상태 수정

즉, loop optimization 직후 `rebuildMap()`과 `lidarUpdate()`가 겹치면서 나던 segmentation fault 가능성은 이전보다 줄어든 상태다.


## 데이터 흐름 상세

### 1. odom 수신

`Bridge::odomDataReceived`

-> `ScanMatchBackend::odomUpdate`

-> 현재 pose prediction 갱신

### 2. scan 수신

`LaserScan::received`

-> scan의 `frame_id`가 `robot_frame`(기본 `base_link`)과 다르면 TF `robot_frame ← frame_id`를
   찾아 LiDAR 장착 위치(extrinsic)로 캐시한다. 뒤집어 단 LiDAR(roll 180°)도 반영된다.
   처음 2초 동안 TF가 없으면 스캔을 버리고 기다리며, 그 뒤에도 없으면 LiDAR가
   `robot_frame` 원점에 있다고 보고(예전 동작) 경고를 계속 낸다.

-> 각 빔을 `robot_frame` 좌표로 옮긴 뒤 빔 시각의 odom 자세로 deskew

-> `/scan_deskewed`(`robot_frame`) 발행, `Bridge::scanDataReceived(xs, ys, 스캔 종료 시각)` emit

`Bridge::scanDataReceived`

-> `ScanMatchBackend::lidarUpdate`

-> latest-value mailbox에 최신 scan과 그 시각 저장

-> backend thread의 `processLatestScan` 예약

-> 예측 포즈를 스캔 시각의 odom 자세로 정렬 (`alignPoseToScanTime`)

-> scan matching 수행

-> `local_map` 누적

-> `predictedPose`, `scanUpdated` emit

-> `/slam_pose`(스캔 시각 스탬프)와 TF `map → odom` 발행

`RosPublisherNode`는 마지막 `map → odom`을 `map_odom_publish_rate`(기본 50 Hz)로 현재 시각에
다시 보낸다. 스캔을 처리할 때만 보내면 TF `map → base_link` 조회가 가장 늦은 공통 시각에
묶여 스캔 주기로만 갱신되기 때문이다. 다시 보내면 `odom → base_link`(로봇 드라이버) 주기로
최신 포즈를 얻는다. SLAM이 `map_odom_hold_time`(기본 1.0 s) 넘게 새 값을 내지 않으면
다시 보내기를 멈춰, 이를 보는 제어기가 pose timeout으로 정지하게 한다.

### 3. submap 생성

`frame_index` 기준으로 일정 scan 수마다

- `local_map`을 world 좌표 점군으로 읽음
- `world_map`에 occupancy 반영
- 현재 pose inverse를 적용해 local 좌표 submap으로 저장
- pose graph에 node 추가
- 이전 node와 odom edge 연결
- `local_map.clearMap()`
- `subMapUpdated(index)` emit

### 4. loop detection

`subMapUpdated`

-> `LoopDetecter::detectLoop`

-> 후보 탐색

-> CSM/NDT 검증

-> loop edge 추가

-> 조건 만족 시 `loopOptimize()` (앞선 보정이 반영되기 전이면 `poseCorrectionApplied`까지 미룸)

-> `optimizedPoseUpdated(index, delta)` emit. index는 최적화한 마지막 노드

### 5. map rebuild

`ScanMatchBackend::poseOptimized`

-> index 뒤의 pose들(최적화가 끝난 뒤 추가된 노드)에 delta 전파

-> 현재 추정 pose도 delta 적용

-> local map 비움 (보정 전 좌표계의 점이 다음 submap에 섞이지 않게)

-> 재구축 세대(requested) 증가 후 `rebuildMapRequested` emit

-> `poseCorrectionApplied` emit (LoopDetecter가 미뤄 둔 최적화를 이어서 실행)

-> 재구축이 끝날 때까지 world map은 매칭 기준에서 빼고 local map만 쓴다

`MapRebuildWorker::rebuildMap`

-> requested 세대를 먼저 읽고, 이미 그 세대까지 끝났으면 건너뜀

-> 모든 submap을 최적화된 pose에 맞춰 다시 world 좌표로 투영

-> occupancy map 재생성 후 world map과 교체

-> 스냅샷 이후 backend가 추가한 submap을 새 맵에 다시 반영

-> completed 세대 기록 → backend가 reference cache를 버리고 world map을 다시 사용


## 현재 scan matching 구현 특징

### 장점

- odom + scan matching을 혼합해서 초기값 안정성 확보
- CSM과 NDT를 분리해 coarse/fine alignment 역할 구분
- local map과 world map을 분리해 최근 관측과 누적 관측을 함께 사용
- loop closure를 넣어 장기 drift를 줄이는 구조

### 현재 구현상 눈에 띄는 특징

- submap 생성 주기는 현재 `5` 프레임이다.
- CSM LUT는 현재 reference 점군에 종속되므로 CSM을 호출하는 프레임에서 생성해 해당 호출에만 사용한다.
- `match_ref_map_`로 local/world 점들을 합친 뒤 reference를 구성한다.
- world reference 점군은 맵 변경 또는 로봇이 캐시 중심에서 0.5m 이상 이동했을 때 갱신한다.
- scan correction은 품질과 innovation 크기에 따라 `0.0~0.35` 범위로 연속 조절한다.
- 품질 기준은 RMSE `0.30m` 이하, inlier ratio `0.35` 이상이며 CSM 실행 시 평균 score `0.18` 이상이다.


## 현재 성능 관련 포인트

### pose graph fallback 개선 상태

g2o가 없을 때도 이제 dense Hessian이 아니라 sparse Hessian을 쓴다.

- 이전: `MatrixXd(3N x 3N)` + `LDLT`
- 현재: `SparseMatrix` + `SimplicialLDLT`

이 변경은 node 수가 늘어날수록 효과가 크다.

### 아직 성능 병목이 될 가능성이 큰 부분

1. `LoopDetecter`가 후보 submap 복사를 수행
2. `runNDT` 내부 cell lookup이 반복적으로 일어남
3. `/map` 발행(`getOccupancyGridData`)과 재구축(`rebuildFromSubmaps`)은 여전히 맵 전체 크기에 비례
   (발행은 2초 throttle을 먼저 확인하고 통과할 때만 격자를 만든다)

맵 저장소는 타일 방식이라 셀당 메모리가 작고, 반경 조회는 주변 타일만 본다.
Painter는 world map이 바뀌었을 때만 다시 복사하고, 재측위 LUT는 맵이 바뀔 때만 다시 만든다.


## 현재 코드에서 주의해서 볼 부분

### 1. `PoseGraph` 내부 mutex와 외부 shared mutex가 혼재

`PoseGraph`는 자체 `mutex_`가 있고,
상위 계층은 별도의 `shared_data_mutex_`를 사용한다.

현재는 큰 문제가 바로 보이진 않지만,
락 순서가 뒤섞이면 deadlock 또는 중복 락 대기 구조가 생길 수 있다.

### 2. `odomUpdate` 적분 방식

현재는 odom 변위를 계산한 뒤 기존 heading 기준으로 world에 투영한다.
회전하면서 이동하는 상황에서 midpoint integration보다 덜 정확할 수 있다.

### 3. `g2o` 경로는 아직 `LinearSolverEigen`

g2o를 쓴다면 `LinearSolverCholmod` 또는 `LinearSolverCSparse`가 일반적으로 더 빠르다.
현재 g2o 경로는 동작은 하지만 sparse graph 관점에서 최적은 아니다.

### 4. LUT 수명과 reference 캐시

LUT는 생성 당시 reference 점군의 경계와 점수장을 담으므로, reference가 바뀐 뒤 재사용하면 오래된 점수장을 조회하게 된다. 현재 구현은 CSM 실행 시 현재 reference로 LUT를 만들고 그 호출이 끝나면 폐기한다.

대신 비용이 큰 world reference 조회 결과인 `cached_world_x_`, `cached_world_y_`를 캐시한다. 이 캐시는 맵 변경 또는 캐시 중심에서 0.5m 이상 이동할 때 무효화한다.

### 5. 멀티 해상도 NDT의 사용 범위

온라인 경로는 CSM 결과 또는 odometry 예측을 초기값으로 단일 해상도 `runNDT`를 호출한다. `runNDTAndGetBestPose`는 별도의 실험용 helper이며, 모든 해상도를 순회하면서 RMSE가 개선된 결과만 다음 단계의 기준으로 채택한다.


## 파일별 요약

- `src/slam/slam.cpp`
	- 전체 객체 생성, signal-slot 연결, thread 분리, rebuild orchestration
- `src/slam/scan_match_backend.cpp`
	- 온라인 localization, local/world map 갱신, submap 생성
- `src/slam/loop_detecter.cpp`
	- loop candidate 탐색, 검증, loop edge 추가, 최적화 트리거
- `src/slam/base/my_pose_graph.cpp`
	- pose graph 저장 및 optimization
- `src/slam/base/map_backend.cpp`
	- occupancy map 업데이트와 static cell 판단
- `src/slam/base/scan_match.cpp`
	- ICP, Gauss-Newton ICP, NDT, CSM 구현
- `src/painter.cpp`
	- 디버그 시각화


## 한 줄 정리

현재 소스는

`odom prediction + CSM/NDT scan matching + submap 기반 pose graph loop closure + occupancy rebuild + Qt visualization`

을 한 프로젝트 안에 직접 구현한 2D SLAM 실험 코드다.

구조는 이미 전체 파이프라인이 연결되어 있고,
최근에는 concurrency 안정성과 pose graph fallback 성능이 일부 개선된 상태다.
