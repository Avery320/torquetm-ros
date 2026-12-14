# torquetm-ros

A TypeScript geometry conversion library for ROS 2 Jazzy Jalisco. This repository currently contains the geometry specification, message mapping, and source scaffold.

`torquetm-ros` 將 Torquetum 的幾何資料轉成 ROS 2 Jazzy 的原生訊息。Torquetum 透過既有 Geometry API 完成取樣、三角化與座標轉換，再以公開規格交給本套件。其他幾何核心也可提供同樣的資料。呼叫端選擇 topic，並透過 Foxglove Bridge、rosbridge 或自己的 ROS 2 publisher 發布。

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
| [src/jazzy/shapes.ts](src/jazzy/shapes.ts) | 點、姿態、多邊形、平面、圖元與網格的訊息組裝 |
| [src/jazzy/markers.ts](src/jazzy/markers.ts) | RViz 的 `Marker` 與 `MarkerArray` 組裝 |
| [src/jazzy/moveit.ts](src/jazzy/moveit.ts) | MoveIt 的 `CollisionObject` 與 `PlanningScene` 差量組裝 |
| [src/index.ts](src/index.ts) | 套件公開入口 |

## 開發

目前可安裝依賴、檢查 TypeScript 並建置骨架。幾何轉換、發布範例與 Jazzy 整合驗證會在後續開發中加入。

```sh
pnpm install
pnpm typecheck
pnpm build
```

訊息規格以 ROS 2 Jazzy 的官方定義為準，ROS 端的整合驗證環境以 Ubuntu 24.04 上的 Jazzy 為基準。[Jazzy 官方發布說明](https://www.openrobotics.org/blog/2024/5/ros-jazzy-jalisco-released)

## 授權

[MIT](LICENSE)
