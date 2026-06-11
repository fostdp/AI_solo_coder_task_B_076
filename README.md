# 水轮机空化噪声监测与寿命评估系统

大型水电站6×混流式水轮机空化在线监测、叶片疲劳寿命评估与智能告警系统。

## 系统架构

```
                        ┌──────────────────────────────────────────────────────┐
                        │                  Nginx (端口 3000)                    │
                        │      Gzip压缩 · 反向代理 · 静态缓存 · SPA路由       │
                        └──────────┬──────────────────────────┬───────────────┘
                                   │ /api/*                  │ /*
                                   ▼                         ▼
┌──────────────┐  UDP:9000  ┌─────────────────────────────────────────┐
│ PXI 模拟器   │───────────▶│       C++ 空化监测服务 (端口 8080)       │
│ (6台×20传感器│            │                                         │
│  1ms间隔)    │            │  ┌─────────────┐   MPSC Queue           │
│  :8091注入   │            │  │ pxi_collector│──────┐                 │
└──────────────┘            │  │ (FFT+特征提取)│      ▼                 │
                            │  └─────────────┘  ┌──────────────────┐  │
                            │                   │cavitation_detector│  │
                            │                   │(IF+AE+归一化+阈值)│  │
                            │                   └──────────────────┘  │
                            │                           │ MPSC Queue  │
                            │                           ▼             │
                            │                   ┌──────────────────┐  │
                            │                   │fatigue_evaluator │  │
                            │                   │(雨流+Miner+S-N)  │  │
                            │                   └──────────────────┘  │
                            │                           │ MPSC Queue  │
                            │                           ▼             │
                            │                   ┌──────────────────┐  │
                            │                   │  alarm_pusher    │  │
                            │                   │(CH+告警+IEC61850)│  │
                            │                   └──────────────────┘  │
                            │              ┌────────┴────────┐       │
                            │              │Prometheus :9090  │       │
                            │              │spdlog 日志       │       │
                            │              └─────────────────┘       │
                            └─────────────────────────────────────────┘
                                   │                    │
                    ┌──────────────▼──┐       ┌─────────▼──────────┐
                    │   ClickHouse    │       │ IEC 61850 模拟器    │
                    │  (端口 8123/9000)│       │  (端口 102/8092)   │
                    │ TTL+冷热分层    │       │  MMS报告接收验证    │
                    │ 物化视图归档    │       │                    │
                    └─────────────────┘       └────────────────────┘
                                  ┌──────────────────────┐
                                  │ Prometheus :9091      │
                                  │ (采集+存储指标)       │
                                  └──────────────────────┘
```

## 目录结构

```
.
├── backend/                    # C++ 后端服务
│   ├── CMakeLists.txt          # CMake构建(v2.0.0)
│   ├── Dockerfile              # 多阶段Docker构建
│   ├── config/
│   │   └── model_config.json   # 外置模型参数
│   ├── include/
│   │   ├── common.h            # 共享类型+MPSC队列+ModelConfig
│   │   ├── pxi_collector.h     # PXI采集模块
│   │   ├── cavitation_service.h# 空化识别模块
│   │   ├── fatigue_service.h   # 疲劳评估模块
│   │   ├── alarm_service.h     # 告警推送模块
│   │   └── ...                 # 其他核心头文件
│   └── src/                    # 实现文件
├── frontend/                   # 前端 SPA
│   ├── index.html              # 主入口
│   ├── css/style.css           # 样式
│   └── src/
│       ├── app.js              # 应用入口+路由
│       ├── turbine_3d_viewer.js# 水轮机剖面图+空化云图
│       ├── blade_detail.js     # 叶片详情面板
│       ├── webglRenderer.js    # WebGL瀑布频谱图
│       └── colorScales.js      # 颜色映射
├── docker/                     # Docker编排
│   ├── docker-compose.yml      # 7容器编排
│   ├── clickhouse/
│   │   ├── config.xml          # 存储分层+压缩+日志
│   │   └── users.xml           # 用户配置
│   ├── prometheus/
│   │   └── prometheus.yml      # 指标采集配置
│   ├── nginx/
│   │   └── default.conf        # Gzip+反向代理+缓存
│   ├── pxi-simulator/Dockerfile
│   └── iec61850-simulator/Dockerfile
├── scripts/
│   ├── pxi_simulator.py        # PXI UDP数据模拟器
│   └── iec61850_simulator.py   # IEC 61850 MMS模拟器
└── sql/
    └── init_clickhouse.sql     # 建表+TTL+物化视图+初始数据
```

## 模块说明

### C++ 后端服务 (模块化管线)

| 模块 | 文件 | 职责 |
|------|------|------|
| `pxi_collector` | `backend/include/pxi_collector.h` + `.cpp` | 高速UDP接收(recvmmsg/IOCP) + FFT频谱特征计算 |
| `cavitation_detector` | `backend/include/cavitation_service.h` + `.cpp` | 孤立森林+深度自编码器+工况归一化+自适应阈值空化识别 |
| `fatigue_evaluator` | `backend/include/fatigue_service.h` + `.cpp` | 流式四点雨流计数 + Miner累积损伤 + S-N曲线寿命计算 |
| `alarm_pusher` | `backend/include/alarm_service.h` + `.cpp` | ClickHouse写入 + 告警判定 + IEC 61850 MMS推送 |

模块间通过 **Dmitry Vyukov MPSC无锁队列** 通信 (Capacity=8192, alignas(64), memory_order acquire/release)。

### 前端模块

| 模块 | 文件 | 职责 |
|------|------|------|
| `Turbine3DViewer` | `frontend/src/turbine_3d_viewer.js` | Canvas 2D水轮机剖面图 + 空化云图 + 点击交互 |
| `BladeDetailPanel` | `frontend/src/blade_detail.js` | 叶片空化历史趋势 + 累计损伤 + 检修建议 |
| WebGL瀑布图 | `frontend/src/webglRenderer.js` | WebGL2频谱瀑布图 + WebWorker顶点生成 + LOD降采样 |

### Docker容器编排

| 容器 | 镜像 | 端口 | 资源限制 |
|------|------|------|---------|
| `cavitation-clickhouse` | clickhouse/clickhouse-server:24.1 | 8123, 9000 | 4GB/2CPU |
| `cavitation-monitor` | 自建C++多阶段构建 | 8080, 9000/udp, 9090 | 2GB/2CPU |
| `pxi-simulator` | 自建Python镜像 | 8091 | 512MB/1CPU |
| `iec61850-simulator` | 自建Python镜像 | 102, 8092 | 256MB/0.5CPU |
| `cavitation-prometheus` | prom/prometheus:v2.51.0 | 9091 | 512MB/0.5CPU |
| `cavitation-frontend` | nginx:1.25-alpine | 3000 | 128MB/0.25CPU |

## 快速部署

### 前置条件

- Docker 24.0+ & Docker Compose v2.20+
- 可选: CMake 3.16+ & GCC 11+ (本地编译C++后端)

### Docker Compose 一键启动

```bash
cd docker
docker-compose up -d

# 观察启动日志
docker-compose logs -f cavitation-monitor

# 检查所有服务状态
docker-compose ps
```

启动顺序: ClickHouse(健康检查) → C++后端(健康检查) → PXI模拟器 + IEC模拟器 + Prometheus + Nginx

### 验证服务状态

```bash
# 前端界面
open http://localhost:3000

# Nginx健康检查
curl http://localhost:3000/health

# C++后端健康检查
curl http://localhost:8080/api/health

# ClickHouse查询
curl 'http://localhost:8123/?query=SELECT+count()+FROM+cavitation_monitor.alarm_record'

# Prometheus指标 (通过Nginx)
curl http://localhost:3000/metrics

# Prometheus控制台
open http://localhost:9091

# PXI模拟器状态
curl http://localhost:8091/status

# IEC 61850模拟器统计
curl http://localhost:8092/stats
```

### 停止服务

```bash
cd docker
docker-compose down        # 保留数据卷
docker-compose down -v     # 清除数据卷(慎用)
```

## PXI模拟器用法

### 基本启动

模拟器默认配置: **6台水轮机 × 20传感器/台 × 1ms间隔**

每台水轮机传感器布局:
- 12个水听器(蜗壳入口/导叶后/尾水管/转轮入口×3/叶片通道×3/转轮出口×3)
- 8个加速度计(蜗壳入口/导叶后/尾水管/转轮入口×2/叶片通道×2/尾水管)

```bash
# Docker内自动启动，或本地运行:
python scripts/pxi_simulator.py \
  --target-ip 127.0.0.1 \
  --target-port 9000 \
  --turbines 6 \
  --sample-rate 1000 \
  --interval-ms 1 \
  --inject-port 8091
```

### 注入空化特征信号

模拟器支持HTTP API动态注入不同阶段的空化特征:

```bash
# 在3号机组7号叶片注入临界空化
curl -X POST http://localhost:8091/inject \
  -H 'Content-Type: application/json' \
  -d '{"turbine_id":3,"blade_id":7,"stage":"critical","intensity":0.8}'

# 在1号机组所有叶片注入发展空化
curl -X POST http://localhost:8091/inject \
  -H 'Content-Type: application/json' \
  -d '{"turbine_id":1,"stage":"developed","intensity":0.9}'

# 全部机组注入初生空化
curl -X POST http://localhost:8091/inject \
  -H 'Content-Type: application/json' \
  -d '{"stage":"incipient","intensity":0.5}'

# 清除所有注入，恢复自然演化
curl -X DELETE http://localhost:8091/inject

# 查询当前所有叶片状态
curl http://localhost:8091/status
```

**空化阶段信号特征:**

| 阶段 | `stage`值 | 水听器特征 | 加速度计特征 |
|------|----------|-----------|------------|
| 无空化 | `none` | 基线噪声(0.1幅值+高斯白噪声) | 基线振动(0.5幅值) |
| 初生空化 | `incipient` | 20-30kHz超声频带增强(幅度∝intensity) | 200-500Hz微振动 |
| 临界空化 | `critical` | 超高频+随机突发脉冲(10%概率)+中频8-13kHz | 500-1000Hz强振动+冲击(5%概率) |
| 发展空化 | `developed` | 全频段强噪声+2-5Hz低频调制+40-60kHz高频 | 宽带随机+5-15Hz低频调制 |

## IEC 61850模拟器

```bash
# 本地运行
python scripts/iec61850_simulator.py --listen-port 102 --http-port 8090

# 查询接收到的MMS报告
curl http://localhost:8092/reports

# 查看统计
curl http://localhost:8092/stats

# 清除报告缓存
curl -X DELETE http://localhost:8092/reports
```

## 模型参数配置

所有模型参数外置于 `backend/config/model_config.json`:

```json
{
  "isolation_forest": { "n_trees": 100, "sample_size": 256 },
  "autoencoder": { "input_dim": 19, "encoding_dim": 16, "learning_rate": 0.001 },
  "ensemble": { "if_weight": 0.6, "ae_weight": 0.4 },
  "adaptive_threshold": { "window_size": 512, "max_offset": 0.15 },
  "condition_normalization": {
    "shift_tolerance": 0.15,
    "head_tolerance": 5.0,
    "power_tolerance": 20.0
  },
  "fatigue": { "cavitation_factor": 1.5, "design_life_hours": 100000 },
  "sn_curve": { "N": [1e2..1e9], "S": [620..170] },
  "signal_processing": { "sample_rate": 50000, "fft_size": 512, "wavelet_levels": 4 },
  "alarm_thresholds": {
    "cavitation_intensity_limit": 0.6,
    "cavitation_developed_limit": 0.8,
    "vibration_velocity_limit": 5.0,
    "fatigue_damage_limit": 0.7
  },
  "server": {
    "udp_port": 9000,
    "api_port": 8080,
    "prometheus_port": 9090,
    "clickhouse_connection": "host=clickhouse;port=9000;user=default;database=cavitation_monitor"
  },
  "logging": { "level": "info", "max_file_size_mb": 10, "max_files": 5 }
}
```

## ClickHouse数据生命周期

存储策略: **tiered** (hot→cold分层，10GB/Part阈值，0.2移动因子)

| 表 | 热数据TTL | 冷存储迁移 | 归档保留 |
|----|----------|-----------|---------|
| `raw_signal` | 7天 | 3天→cold | - |
| `spectrum_feature` | 90天 | 30天→cold | - |
| `cavitation_status` | 365天 | 90天→cold | 物化视图→3年 |
| `fatigue_damage` | 365天 | 90天→cold | 物化视图→5年 |
| `alarm_record` | 180天 | 60天→cold | - |

物化视图:
- `cavitation_status_daily_mv` → `cavitation_status_archive` (日聚合: avg/max/p95/count)
- `fatigue_damage_daily_mv` → `fatigue_damage_archive` (日聚合: max/sum/min)

配置文件: `docker/clickhouse/config.xml` (LZ4压缩 + 存储分层 + 查询日志TTL 7天)

## Prometheus监控指标

| 指标 | 类型 | 说明 |
|------|------|------|
| `cavitation_udp_packets_total` | Counter | 接收UDP包总数 |
| `cavitation_udp_bytes_total` | Counter | 接收UDP字节数 |
| `cavitation_fft_computed_total` | Counter | FFT计算总数 |
| `cavitation_detected_total` | Counter | 空化检测次数(按阶段) |
| `cavitation_alarms_fired_total` | Counter | 告警触发次数(按严重度) |
| `cavitation_iec61850_sent_total` | Counter | IEC 61850推送次数 |
| `cavitation_queue_depth` | Gauge | MPSC队列深度(collector/cavitation/fatigue/alarm) |
| `cavitation_pipeline_latency_ms` | Histogram | 管线端到端延迟(bucket: 0.1/0.5/1/2/5/10/20/50/100ms) |
| `cavitation_active_blades` | Gauge | 活跃空化叶片数 |
| `cavitation_model_retrain_total` | Counter | 模型重训次数 |

## 日志

C++服务使用 **spdlog** 异步日志，同时输出到:
- **控制台**: 彩色格式 `[%Y-%m-%d %H:%M:%S.%e] [%^%l%$] [%t] %v`
- **文件**: `logs/cavitation_monitor.log` (10MB轮转，保留5个，异步写入8192条队列)

各模块日志要点:
- `PXICollector`: 启动/停止/队列溢出(每1000条警告)
- `CavitationService`: 启动/停止/模型重训/30s周期检测统计
- `FatigueService`: 启动/停止/损伤>50%警告/60s周期分析统计
- `AlarmService`: 启动/停止/每次告警(严重度+机组+叶片+IEC状态)

```bash
# Docker内查看日志
docker-compose logs -f cavitation-monitor

# 本地查看日志
tail -f backend/logs/cavitation_monitor.log
```

## 前端部署

Nginx配置要点 (`docker/nginx/default.conf`):
- **Gzip压缩**: level=6, 最小256字节, 覆盖JS/CSS/JSON/XML/SVG/字体
- **API反向代理**: `/api/*` → `cavitation-monitor:8080`, keepalive=32, proxy_buffering=off
- **静态资源缓存**: JS/CSS/图片/字体 7天 immutable
- **SPA路由**: `try_files $uri $uri/ /index.html`
- **Prometheus代理**: `/metrics` → `cavitation-monitor:9090/metrics`

## 本地开发 (无Docker)

```bash
# 启动ClickHouse (Docker)
docker run -d --name clickhouse -p 8123:8123 -p 9000:9000 \
  -v $(pwd)/sql/init_clickhouse.sql:/docker-entrypoint-initdb.d/init.sql \
  -v $(pwd)/docker/clickhouse/config.xml:/etc/clickhouse-server/config.d/custom.xml:ro \
  clickhouse/clickhouse-server:24.1

# 编译C++后端
cd backend && mkdir build && cd build
cmake -DCMAKE_BUILD_TYPE=Release ..
make -j$(nproc)

# 启动后端
./cavitation_monitor --config ../config/model_config.json

# 启动PXI模拟器
python scripts/pxi_simulator.py --target-ip 127.0.0.1 --target-port 9000

# 启动IEC 61850模拟器
python scripts/iec61850_simulator.py --listen-port 102 --http-port 8090

# 启动前端
cd frontend && python -m http.server 3000
```
