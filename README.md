# torquetm-ros

A TypeScript geometry conversion library for ROS 2 Jazzy Jalisco.

`torquetm-ros` 提供 Torquetum 幾何與 ROS 2 Jazzy 原生訊息的轉換。Torquetum 透過既有 Geometry API 完成取樣、三角化與座標轉換，再以公開規格交給本套件。其他幾何核心也可提供同樣的資料。呼叫端選擇 topic，並透過 Foxglove Bridge、rosbridge 或自己的 ROS 2 publisher 發布。

```text
Torquetum Geometry → 公開幾何規格 → Jazzy 訊息 → 呼叫端的 publisher
```

## 文件

- [幾何規格](docs/geometry-spec.md) 定義共用資料、座標、擺放、幾何精度與轉換責任。
- [Jazzy 訊息對照表](docs/jazzy-message-map.md) 逐列對應 11 種 Tor 幾何，並說明原生幾何、RViz 顯示與 MoveIt 碰撞的開發順序。

## 原始碼

| 位置 | 責任 |
| --- | --- |
| [src/geometry-spec.ts](src/geometry-spec.ts) | 公開幾何契約的入口 |
| [src/jazzy/shapes.ts](src/jazzy/shapes.ts) | 幾何訊息轉換與碰撞形狀解碼 |
| [src/jazzy/poses.ts](src/jazzy/poses.ts) | 姿態、姿態序列、路徑及 TF 訊息 |
| [src/jazzy/markers.ts](src/jazzy/markers.ts) | RViz 的 `Marker` 與 `MarkerArray` 組裝 |
| [src/jazzy/moveit.ts](src/jazzy/moveit.ts) | `CollisionObject` 與 MoveIt 世界場景差量 |
| [src/jazzy/point-cloud.ts](src/jazzy/point-cloud.ts) | `PointCloud2` 的 XYZ 編碼與解碼 |
| [src/index.ts](src/index.ts) | 套件公開入口 |

## 使用

套件提供 ROS 2 Jazzy 的標準幾何、顯示、點雲、姿態、路徑與 TF 訊息轉換。`toMarker` 和 `toMarkerArray` 可將 Torquetum 的 11 種幾何轉為 RViz 顯示資料。Torquetum 的發布入口依幾何顯示、點雲、點位、姿態、路徑和座標系六類使用這些 API。個別訊息的輸入與欄位見 [Jazzy 訊息對照表](docs/jazzy-message-map.md)。

```ts
import { ROS_MARKER_ARRAY_TYPE, toMarkerArray } from 'torquetm-ros';

const message = toMarkerArray(
  [{ id: 'point-1', geometry: { kind: 'point', position: [0.1, 0.2, 0.3] } }],
  { frameId: 'world', stamp: { sec: 0, nanosec: 0 } },
  { namespace: 'example' },
);

// Pass the message to the application's ROS publisher.
bridge.publishTopic('/visualization_marker_array', ROS_MARKER_ARRAY_TYPE, message);
```

Marker 的名稱空間由發布來源與物件路徑組成。用同一組 `ns` 和 `id` 再次發布會更新原標記。`toMarkerDelete(marker)` 使用原標記身份組裝標準 `DELETE`。`lifetime` 可指定標記的存續時間，預設為零。時間戳為零時，tf2 會查找最新可用的變換。[ROS Marker](https://github.com/ros2/common_interfaces/blob/jazzy/visualization_msgs/msg/Marker.msg) · [tf2 查詢介面](https://github.com/ros2/geometry2/blob/jazzy/tf2/include/tf2/buffer_core.hpp)

`toPlanningSceneDiff({ add, remove })` 組裝 MoveIt 的世界場景差量。以同一個 ID 加入可更新碰撞物件，移除需指定 ID。群組的局部位姿保留在各碰撞形狀上。呼叫端可將結果放入 `ApplyPlanningScene` 請求的 `scene` 欄位。[MoveIt 2.6.0](https://github.com/moveit/moveit_msgs/blob/2.6.0/srv/ApplyPlanningScene.srv)

`readCollisionShape({ kind, value })` 驗證及解碼標準 SolidPrimitive、Mesh 或 Plane，還原為共用幾何規格，供 PlanningScene 顯示及 Bake 使用。

`toPointCloud2(items, frame)` 將多個 Point 的位姿套到同一 Frame，打包為公尺制的 XYZ Float32 點雲。`readPointCloud2(message)` 依來源的欄位、位元組順序與每列步距取回 XYZ 與來源 Frame，略過無效座標。[Jazzy PointCloud2](https://github.com/ros2/common_interfaces/blob/jazzy/sensor_msgs/msg/PointCloud2.msg)

`toPointCloud2`、`toPoseArray` 與 `toPath` 接受空集合以組裝空快照。`readPoint` 與 `readPose` 驗證並還原標準 ROS 點位和姿態，呼叫端可共用於 PointStamped、PoseStamped、PoseArray 與 Path 顯示。

`readRosBytes` 統一解碼 ROSBridge 的 JSON 位元組陣列、Base64 與 CDR buffer，供點雲、影像及其他二進位資料使用。JSON 陣列的項目須為 0 至 255 的整數。非空點雲資料長度須符合宣告的列步距與高度。

## 開發

```sh
pnpm install
pnpm typecheck
pnpm test
```

`pnpm test` 會建置 `dist`，再驗證原生 Jazzy 訊息、群組位姿及網格索引。需要單獨更新 `dist` 時可執行 `pnpm build`。

訊息規格以 ROS 2 Jazzy 的官方定義為準，ROS 端的整合驗證環境以 Ubuntu 24.04 上的 Jazzy 為基準。[Jazzy 官方發布說明](https://www.openrobotics.org/blog/2024/5/ros-jazzy-jalisco-released)

## 授權

[MIT](LICENSE)
