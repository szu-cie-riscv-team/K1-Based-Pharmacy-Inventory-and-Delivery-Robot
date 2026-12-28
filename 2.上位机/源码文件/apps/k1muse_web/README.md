# K1Muse 网页前端

TypeScript + Vite + Canvas 实现的浏览器操作台。仓库页按需加载 Three.js，ArUco 标记打印使用本地静态图案。网页在浏览器中渲染；板端 `k1muse_web/web_operator` 负责状态、配置与请求转发。

## 目录

| 文件 | 职责 |
| --- | --- |
| `src/main.ts` | 页面框架、连接、总览、建图与导航、遥控 |
| `src/connection.ts` | Foxglove WebSocket 连接、控制/显示通道 |
| `src/core.ts` | 话题解析、状态归约、速度限幅等共享逻辑 |
| `src/map.ts` | 二维地图绘制、标点编辑 |
| `src/warehouse.ts`、`warehouse_*.ts` | 仓库配置/管理、三维场景、库存、药单、ArUco 标签打印 |
| `src/warehouse_scene.ts` | Three.js 仓库场景 |
| `src/drug_catalog.ts`、`intent.ts`、`debug.ts` | 药品目录编辑、意图模式、Debug 工具 |
| `src/*.test.ts` | 前端单元测试 |
| `test/ignore-css.mjs` | 测试用 CSS 忽略加载器 |

## 开发与构建

```bash
cd apps/k1muse_web
npm ci
npm run dev      # Vite 开发服务，默认 5173
npm test         # tsx --test 运行前端测试
npm run build    # tsc --noEmit && vite build，输出到 ros2_ws/src/k1muse_web/web/
```

构建产物必须随 `k1muse_web` 一起部署；只修改 TypeScript 不会自动更新已部署页面。Windows 与 WSL 各自安装 `node_modules`。

## 页面功能

- **总览**：连接机器人（默认使用当前页面主机名，不预置站点 IP）、查看模式、就绪状态与快捷入口。
- **建图与导航**：地图绘制/加载、标点增删改、使用当前位置、导航目标提交、遥控（仅此页开放）。
- **仓库配置**：货架/层/药名/ArUco ID/位置编辑，草稿保存与同步，人工改写库存数量，标签打印。
- **仓库管理**：只读三维布局与库存，药品搜索，多药取药清单（清单最多 255 盒，每趟最多 3 盒，关闭平台交付时整单限 3 盒），盘点/取药/补货任务启动与进度/状态查询，药盒文字核验结果表。
- **意图识别模式**：查看/编辑云端 API 配置、云端提示词、启动模式（rules/cloud/local）。
- **Debug**：模拟唤醒、文字注入、原点复位与恢复入口。

补货任务状态会显示 OCR 确认后的药名来源（`OCR确认` / `OCR纠偏` / `YOLO标签` / `配置覆写`）；「药盒文字核验」表展示每盒的预期药名、诊断、识别文字与错误。

## 接口约定

- 后端操作统一走 `/k1muse/web/request` 的 `WebRequest` JSON RPC（经 Foxglove Bridge `service_whitelist`）；状态经 `/k1muse/web/state` 推送。
- 浏览器只发送语义请求，不直接生成机械动作或发布 `/cmd_vel` 之外的底盘指令；遥控只在地图页可用并受失焦保护。
- 页面隐藏/失焦时释放非必要订阅，恢复可见后通过显式状态查询补齐。
