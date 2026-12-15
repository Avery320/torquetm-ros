# ROS 2 Jazzy 訊息對照表

ROS 2 Jazzy 的標準型別以 `common_interfaces` 為準。MoveIt 階段以 Jazzy 發行的 `moveit_msgs 2.6.0` 為目標。位置、姿態與群組的解讀方式見 [幾何規格](geometry-spec.md)。[Jazzy common_interfaces](https://github.com/ros2/common_interfaces/tree/jazzy) · [Jazzy 發行清單](https://github.com/ros/rosdistro/blob/master/jazzy/distribution.yaml#L6828) · [MoveIt 2.6.0 訊息](https://github.com/moveit/moveit_msgs/tree/2.6.0/msg)

## Tor 幾何對照

顯示欄的圖元由 `visualization_msgs/msg/Marker` 表達，需要一批圖元時組成 `MarkerArray`。碰撞欄的形狀由 `moveit_msgs/msg/CollisionObject` 封裝，場景更新時可放入 `PlanningScene`。表中的「需指定」表示應由呼叫端明確提供適合的形狀或用途。[Marker](https://github.com/ros2/common_interfaces/blob/jazzy/visualization_msgs/msg/Marker.msg) · [MarkerArray](https://github.com/ros2/common_interfaces/blob/jazzy/visualization_msgs/msg/MarkerArray.msg) · [CollisionObject](https://github.com/moveit/moveit_msgs/blob/2.6.0/msg/CollisionObject.msg)

| Tor 輸入 | 原生幾何訊息 | RViz 顯示 | MoveIt 碰撞 |
| --- | --- | --- | --- |
| `point` | 單點 `geometry_msgs/msg/PointStamped`，多點 `sensor_msgs/msg/PointCloud2` | `POINTS` | 需指定有尺寸的碰撞形狀 |
| `line` | 兩個端點送入線段 Marker | `LINE_LIST` | 需指定碰撞形狀 |
| `plane` | 定位用 `geometry_msgs/msg/PoseStamped`，無限平面用 `shape_msgs/msg/Plane` | 有限長度的坐標軸用 `LINE_LIST` | 明確指定為無限碰撞平面時用 `planes` |
| `cross-section` | 單一簡單閉合輪廓可用 `PolygonStamped`，有孔或多個區域的填充改用 `Mesh` | 閉合輪廓用 `LINE_STRIP`，填充用 `TRIANGLE_LIST` | 明確選用填充網格時可用 `meshes` |
| `polyline` | 單一簡單閉合平面輪廓可用 `PolygonStamped`，其他折線使用 Marker | 兩點線段用 `LINE_LIST`，其餘折線用 `LINE_STRIP` | 需指定碰撞形狀 |
| `circle` | 利用既有取樣輸出閉合折線 | `LINE_STRIP` | 需指定碰撞形狀 |
| `curve` | 弧、橢圓、NURBS 與擷取的 OCCT 邊皆可輸出取樣折線 | `LINE_STRIP` | 需指定碰撞形狀 |
| `triangle-mesh` | `shape_msgs/msg/Mesh` | `TRIANGLE_LIST` | `meshes` |
| `surface` | 保留修剪後範圍的三角網格 | `TRIANGLE_LIST` | 明確選用曲面網格時可用 `meshes` |
| `brep` | 可完整表示的 Box、Sphere、Cylinder、Cone 用 `SolidPrimitive`，其他 BRep 用 `Mesh` | 可用 `CUBE`、`SPHERE`、`CYLINDER`，其他形狀用 `TRIANGLE_LIST` | `primitives` 或 `meshes`，保存各形狀擺放 |
| `group` | 逐項轉換並組合父子姿態 | 一組 `MarkerArray` | 依物件 ID 與用途組成碰撞形狀或場景中的多個物件 |

`PolygonStamped` 的 `Polygon` 使用 `Point32`，第一點與最後一點隱含相連。獨立的 `shape_msgs/Mesh` 只有頂點和三角面。當網格需要跟隨座標框架和姿態，使用帶 `Header` 及姿態的 Marker 或 `CollisionObject` 封裝。[PolygonStamped](https://github.com/ros2/common_interfaces/blob/jazzy/geometry_msgs/msg/PolygonStamped.msg) · [Polygon](https://github.com/ros2/common_interfaces/blob/jazzy/geometry_msgs/msg/Polygon.msg) · [Mesh](https://github.com/ros2/common_interfaces/blob/jazzy/shape_msgs/msg/Mesh.msg)

Torquetum 的 `Publish MarkerArray` 將選取的幾何組成一個 `MarkerArray`。截面顯示所有外框、內孔與分離的輪廓。採用剛體擺放的 Box、Sphere 和 Cylinder 可直接使用 Marker 圖元。圓錐、其他 BRep 和需套用非剛體變換的 BRep 使用 Geometry 的三角網格。個別原生訊息由呼叫端選擇對應的轉換函式。

## 訊息開發順序

1. **幾何與顯示**。已支援 `PointStamped`、`PoseStamped`、`PolygonStamped`、`Plane`、`SolidPrimitive`、`Mesh`、`Marker` 與 `MarkerArray`。11 種 Tor 幾何均有顯示映射。
2. **MoveIt 場景**。已共用第一階段的圖元和網格，組成 `CollisionObject` 與 `PlanningScene`。物件姿態相對於其 `header.frame_id`，形狀姿態相對於物件。更新世界場景時，以 `is_diff = true` 傳遞有明確 ID 的物件變更。[CollisionObject 2.6.0](https://github.com/moveit/moveit_msgs/blob/2.6.0/msg/CollisionObject.msg) · [PlanningScene 2.6.0](https://github.com/moveit/moveit_msgs/blob/2.6.0/msg/PlanningScene.msg)
3. **基準與點雲**。點位與工作平面可分別發布為 `PointStamped` 和 `PoseStamped`。`PointCloud2` 可將多個 Point 編碼為同一 Frame 的 XYZ 公尺座標，也可解碼收到的點雲。精確 CAD 幾何的 STEP 或 BREP 交換留待專用介面。[PointCloud2](https://github.com/ros2/common_interfaces/blob/jazzy/sensor_msgs/msg/PointCloud2.msg)

`torquetm-ros` 提供訊息型別與欄位資料。topic 名稱、連線、編碼與發布由呼叫端提供，故同一份轉換結果可交給不同的 ROS 2 傳輸介面。
