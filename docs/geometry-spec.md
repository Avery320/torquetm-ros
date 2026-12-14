# 幾何規格

這份規格定義幾何提供端和 `torquetm-ros` 之間的資料。Torquetum 以 `TorGeoPayload` 作為建模資料，使用既有 Geometry API 解析曲線、曲面、BRep 與物件擺放。轉換模組接收已求值的幾何，產出呼叫端指定的 ROS 2 Jazzy 訊息。11 種來源型別列在 [Jazzy 訊息對照表](jazzy-message-map.md)。

## 座標與物件擺放

- 長度與座標使用公尺，角度使用弧度。所有座標、尺寸與姿態欄位須為有限數值。[ROS REP 103](https://github.com/ros-infrastructure/rep/blob/master/rep-0103.rst)
- 幾何數值使用物件的局部座標。物件的 `pose` 表示從局部座標到父座標的剛體擺放，包含平移與依 `x, y, z, w` 排列的單位四元數。省略姿態時採用單位變換。
- 根層父座標由呼叫端提供 `frameId`。巢狀群組的子項目以群組為父座標，轉換時依階層順序組合姿態。若已將完整擺放套入頂點，輸出頂點便已位於參考座標中，有姿態欄位的訊息在此情況下使用單位變換。
- 縮放、鏡射與剪切由幾何提供端先套入幾何。形狀在變換後仍可用標準圖元完整表達時，才輸出原生圖元。
- 需要 `Header` 的輸出使用呼叫端提供的 `frameId` 與 ROS 時間戳。呼叫端使用專案已解析的參考座標，並透過 `frame_id` 告知接收端。[Header 訊息](https://github.com/ros2/common_interfaces/blob/jazzy/std_msgs/msg/Header.msg)

場景或顯示物件應採用呼叫端提供的穩定 `id`，讓同一物件可更新或移除。MoveIt 使用字串 ID，Marker 使用 `ns` 與整數 `id` 的組合。Marker 的名稱空間與 ID 分配須在同一個發布來源內保持一致。[Marker](https://github.com/ros2/common_interfaces/blob/jazzy/visualization_msgs/msg/Marker.msg) · [CollisionObject](https://github.com/moveit/moveit_msgs/blob/2.6.0/msg/CollisionObject.msg)

## 公開幾何資料

下列資料形狀是所有幾何來源共用的轉換入口。同一種輸出可來自 Modeling、Asterism、匯入檔案或其他幾何核心。

每個 `TorRosGeometryItem` 以 `id` 和 `geometry` 表示一筆資料，並可帶 `pose`。同一群組內的子項目各有自己的 ID 和局部姿態。

| 類型 | 資料 |
| --- | --- |
| `point` | `position` 保存局部 `x, y, z` 座標。 |
| `polyline` | 有序的三維頂點與 `closed`。閉合時由輸出格式補上閉合段。直線由兩個端點構成，圓、弧、NURBS 和 BRep 邊由幾何提供端取樣。 |
| `plane` | 局部原點 `origin`、法向量 `normal` 與 X 軸方向 `direction`。法向量與 X 軸方向為互相垂直的單位向量。 |
| `primitive` | Box 的三軸邊長、Sphere 的半徑，以及 Cylinder 或 Cone 的高度與半徑。尺寸為正值，圖元的包圍盒中心位於局部原點，Cylinder 與 Cone 沿局部 Z 軸。Cone 用於 Marker 時，提供同一局部座標系的 `mesh`。 |
| `mesh` | `positions` 依序以三個數值保存一個頂點，`indices` 以三個零起算的頂點索引保存一個三角面。不帶索引時，依序每三個頂點組成一個三角面。索引須落在頂點範圍內，三角面須有非零面積。 |
| `group` | `members` 保存有序的幾何項目，可再包含群組。輸出依目標訊息組合成員。 |

平面作為定位基準時，保留原點與兩個方向來建立姿態。當它明確代表無限平面時，使用其法向量與原點求平面方程。截面可提供多條閉合輪廓，也可提供依原填充規則三角化的網格。輸出填充網格時須保留孔洞和分離區域。[ROS Plane](https://github.com/ros2/common_interfaces/blob/jazzy/shape_msgs/msg/Plane.msg) · [ROS SolidPrimitive](https://github.com/ros2/common_interfaces/blob/jazzy/shape_msgs/msg/SolidPrimitive.msg)

## 精度與轉換行為

- 可用標準圖元表達的資料保留尺寸和姿態。曲線取樣與曲面三角化沿用來源 Geometry API，顯示與規劃可共用同一份網格。
- 開放線、帶多個輪廓的截面和混合群組，按指定輸出保留可表達的幾何。碰撞輸出需要明確指定碰撞形狀，點和線的顯示大小無法作為碰撞厚度的來源。
- `shape_msgs/Mesh` 保留位置與三角面索引。CAD 的曲面參數、修剪曲線、拓撲、材質和 UV 需要各自適用的交換格式。圓與 NURBS 的折線、Surface 與一般 BRep 的三角面皆為離散表示。[ROS Mesh](https://github.com/ros2/common_interfaces/blob/jazzy/shape_msgs/msg/Mesh.msg)
- 參數無效、座標框架缺失、來源缺少必要取樣，或指定訊息無法表示所選幾何時，轉換端應回報原因與受影響的項目。呼叫端依結果決定是否發布。
- STEP 或 BREP 保真交換留待獨立規格，用於接收端仍需做 CAD 編輯的情境。標準 Jazzy 發布使用已轉換的幾何。
