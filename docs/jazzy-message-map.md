# ROS 2 Jazzy 訊息對照表

ROS 2 Jazzy 的標準型別以 `common_interfaces` 為準。MoveIt 階段以 Jazzy 發行的 `moveit_msgs 2.6.0` 為目標。位置、姿態與群組的解讀方式見 [幾何規格](geometry-spec.md)。[Jazzy common_interfaces](https://github.com/ros2/common_interfaces/tree/jazzy) · [Jazzy 發行清單](https://github.com/ros/rosdistro/blob/master/jazzy/distribution.yaml#L6828) · [MoveIt 2.6.0 訊息](https://github.com/moveit/moveit_msgs/tree/2.6.0/msg)

## Tor 幾何對照

顯示欄的圖元由 `visualization_msgs/msg/Marker` 表達，需要一批圖元時組成 `MarkerArray`。碰撞欄的形狀由 `moveit_msgs/msg/CollisionObject` 封裝，場景更新時可放入 `PlanningScene`。表中的「需指定」表示應由呼叫端明確提供適合的形狀或用途。[Marker](https://github.com/ros2/common_interfaces/blob/jazzy/visualization_msgs/msg/Marker.msg) · [MarkerArray](https://github.com/ros2/common_interfaces/blob/jazzy/visualization_msgs/msg/MarkerArray.msg) · [CollisionObject](https://github.com/moveit/moveit_msgs/blob/2.6.0/msg/CollisionObject.msg)

| Tor 輸入 | 原生幾何訊息 | RViz 顯示 | MoveIt 碰撞 |
| --- | --- | --- | --- |
| `point` | 單點 `geometry_msgs/msg/PointStamped`，多點 `sensor_msgs/msg/PointCloud2` | `POINTS` | 需指定有尺寸的碰撞形狀 |
| `line` | 有向線段的起點到終點可轉為 `Vector3` 或 `Vector3Stamped` | `LINE_LIST` | 需指定碰撞形狀 |
| `plane` | 姿態、四元數、變換和 `shape_msgs/msg/Plane` | 有限長度的坐標軸用 `LINE_LIST` | 明確指定為無限碰撞平面時用 `planes` |
| `cross-section` | 單一閉合輪廓可用 `PolygonStamped`，有孔或多個輪廓可用 `MarkerArray` | 閉合輪廓用 `LINE_STRIP` | 明確選用填充網格時可用 `meshes` |
| `polyline` | 單一簡單閉合平面輪廓可用 `PolygonStamped`，其他折線使用 Marker | 兩點線段用 `LINE_LIST`，其餘折線用 `LINE_STRIP` | 需指定碰撞形狀 |
| `circle` | 利用既有取樣輸出閉合多邊形 | `LINE_STRIP` | 需指定碰撞形狀 |
| `curve` | 沿用 OCCT 曲線取樣，閉合平面輪廓可轉為多邊形 | `LINE_STRIP` | 需指定碰撞形狀 |
| `triangle-mesh` | `shape_msgs/msg/Mesh` | `TRIANGLE_LIST` | `meshes` |
| `surface` | 保留修剪後範圍的三角網格 | `TRIANGLE_LIST` | 明確選用曲面網格時可用 `meshes` |
| `brep` | Box、Sphere、Cylinder、Cone 與直線封閉多邊形的垂直擠出可轉為 `SolidPrimitive`。BRep 也可用既有三角化輸出 `Mesh` | 可用 `CUBE`、`SPHERE`、`CYLINDER`，其他形狀用 `TRIANGLE_LIST` | `primitives` 或 `meshes`，保存各形狀擺放 |
| `group` | 逐項轉換並組合父子姿態 | 一組 `MarkerArray` | 依物件 ID 與用途組成碰撞形狀或場景中的多個物件 |

`PolygonStamped` 的 `Polygon` 使用 `Point32`，第一點與最後一點隱含相連。獨立的 `shape_msgs/Mesh` 只有頂點和三角面。當網格需要跟隨座標框架和姿態，使用帶 `Header` 及姿態的 Marker 或 `CollisionObject` 封裝。[PolygonStamped](https://github.com/ros2/common_interfaces/blob/jazzy/geometry_msgs/msg/PolygonStamped.msg) · [Polygon](https://github.com/ros2/common_interfaces/blob/jazzy/geometry_msgs/msg/Polygon.msg) · [Mesh](https://github.com/ros2/common_interfaces/blob/jazzy/shape_msgs/msg/Mesh.msg)

Torquetum 的 `Publish MarkerArray` 將選取的幾何組成一個 `MarkerArray`。截面顯示所有外框、內孔與分離的輪廓。採用剛體擺放的 Box、Sphere 和 Cylinder 可直接使用 Marker 圖元。圓錐、其他 BRep 和需套用非剛體變換的 BRep 使用 Geometry 的三角網格。個別原生訊息由呼叫端選擇對應的轉換函式。

## 標準訊息與輸入

| 套件 | 訊息 | 輸入 |
| --- | --- | --- |
| `geometry_msgs` | `Point`、`Point32`、`PointStamped` | 單一點 |
| `geometry_msgs` | `Vector3`、`Vector3Stamped` | 有向線段或位移向量。轉換只套用旋轉 |
| `geometry_msgs` | `Polygon`、`PolygonStamped`、`PolygonInstance`、`PolygonInstanceStamped` | 單一閉合平面輪廓。Instance 需要整數 ID，接受 JavaScript 安全整數 |
| `geometry_msgs` | `Pose`、`PoseStamped`、`PoseArray`、`Pose2D` | 一個或一組已定位的 Plane。`Pose2D` 用於既有的 XY 平面訂閱端 |
| `geometry_msgs` | `PoseWithCovariance`、`PoseWithCovarianceStamped` | Plane 與輸出 Frame 中的 36 個列優先協方差值 |
| `geometry_msgs` | `Quaternion`、`QuaternionStamped`、`Transform`、`TransformStamped` | Plane 的方向或完整位姿。帶框架的變換需要 Child Frame |
| `tf2_msgs` | `TFMessage` | 已指定父子框架的 TransformStamped 序列 |
| `shape_msgs` | `Plane`、`Mesh`、`SolidPrimitive` | 無限平面、三角面或解析圖元。MeshTriangle 隨 Mesh 封裝 |
| `sensor_msgs` | `PointCloud2`、`PointCloud` | 一組已定位的點。PointCloud 供舊版接收端使用 |
| `visualization_msgs` | `Marker`、`MarkerArray` | 一個或多個顯示幾何 |
| `nav_msgs` | `Path`、`Goals` | 有順序的姿態序列 |
| `nav_msgs` | `GridCells`、`MapMetaData`、`OccupancyGrid` | 格子中心與尺寸，或地圖原點、解析度和格數。佔據地圖另帶逐列的 int8 資料 |

運動與量測型別需要速度、加速度、受力、質量、慣量、掃描或投影等來源。互動 Marker 由 ROS 互動伺服器提供。幾何轉換使用呼叫端選定的位姿和已求值的點、輪廓、圖元或網格。 [geometry_msgs](https://github.com/ros2/common_interfaces/tree/jazzy/geometry_msgs/msg) · [nav_msgs](https://github.com/ros2/common_interfaces/tree/jazzy/nav_msgs/msg) · [sensor_msgs](https://github.com/ros2/common_interfaces/tree/jazzy/sensor_msgs/msg)

MoveIt 的 `CollisionObject` 和 `PlanningScene` 使用同一組圖元與網格轉換，透過 `ApplyPlanningScene` 可更新具名物件。物件姿態以 `header.frame_id` 定位，各形狀姿態以所在物件定位。 [CollisionObject 2.6.0](https://github.com/moveit/moveit_msgs/blob/2.6.0/msg/CollisionObject.msg) · [PlanningScene 2.6.0](https://github.com/moveit/moveit_msgs/blob/2.6.0/msg/PlanningScene.msg)

`torquetm-ros` 提供訊息型別與欄位資料。topic 名稱、連線、編碼與發布由呼叫端提供，故同一份轉換結果可交給不同的 ROS 2 傳輸介面。
