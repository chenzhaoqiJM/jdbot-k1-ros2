# JDBot K1 网页遥控、建图与导航

`jdbot_web` 是 ROS 2 Humble 的 C++17 节点。它在小车上托管 HTTP 页面、管理 ROS 进程、发布速度并将栅格地图编码为 PNG。浏览器用原生 JavaScript 和 Canvas 处理按键、缩放和图层绘制，无需在电脑上安装 ROS 或前端依赖。

## 运行

先确保没有其他底盘、雷达或建图程序占用串口或话题。以下命令在电脑上执行。主机重启后需再次启动服务。

```bash
ssh pipro2@pipro2-spacemitk1xmusepiproboard.local '~/jdbot_ws/jdbot-k1-ros2/web/service.sh start'
ssh pipro2@pipro2-spacemitk1xmusepiproboard.local '~/jdbot_ws/jdbot-k1-ros2/web/service.sh status'
ssh pipro2@pipro2-spacemitk1xmusepiproboard.local 'tail -n 50 ~/jdbot_ws/jdbot_web.log'
```

优先访问 <http://pipro2-spacemitk1xmusepiproboard.local:8080/>，也可使用当前 IPv4 地址 <http://10.0.90.10:8080/>。服务启动时按仓库的 [快速启动说明](../car-ydlidar-simple.md) 拉起 C++ 差速底盘，等待 `/odom_base` 和 `/cmd_vel` 订阅者就绪。底盘默认使用 `/dev/ttyACM0`，雷达优先使用板载 CP2102 的 `/dev/serial/by-id/` 稳定路径，不存在时沿用驱动配置的 `/dev/ttyUSB0`。可设置 `JDBOT_LIDAR_PORT` 指定雷达串口，或设置 `JDBOT_LIDAR_PARAMS` 指向完整参数文件。启动脚本只在用户缓存目录生成参数副本。若扫描中 USB 断连，待设备重新接入后再次启动任务。

1. 确认小车周围安全，在视线范围内操作。按住 ↑、↓ 前进或后退，单按 ←、→ 原地左转或右转，按住前后键配合左右键可沿弧线行驶。也可按住页面按钮。
   - **Q 原地左转，E 原地右转**。专用旋转键优先于方向键，线速度固定为零。松开旋转键后停车，重新按下方向键才继续行驶。
   - 拖动「线速度」和「角速度」滑块可独立调节，按住方向键时的修改会随下一条控制指令生效。上方实测值来自底盘里程计。速度设置仅在当前页面生效，刷新后恢复默认。

   | 参数 | 默认值 | 调节范围 | 步长 |
   | --- | --- | --- | --- |
   | 线速度 | 0.25 m/s | 0.01–0.50 m/s | 0.01 m/s |
   | 角速度 | 0.50 rad/s | 0.05–1.50 rad/s | 0.05 rad/s |

2. 松键、空格、Esc、红色方块或页面失焦会立即请求停车。手动遥控时，服务端连续 380 ms 没有收到有效指令就发布零速度，底盘另有独立的 400 ms 超时。页面超过 500 ms 未更新状态会停止遥控。服务端拒绝超过 600 ms 的状态时间戳，并限制指令最迟在该时间戳后 650 ms 失效。网页没有避障和硬件急停能力。编辑地图名称时方向键用于移动光标，点击输入框以外的位置恢复遥控。
3. 点击「开始建图」，服务启动 `start_ydlidar.launch.py`，收到 `/scan` 后运行 `ros2 launch jdbot_slam cartographer.launch.py`。等待首帧 `/map`，地图会叠加 TF 位姿、实时扫描点和当前页面记录的轨迹。可滚轮缩放、拖拽或点击适应地图。刷新页面会重置轨迹和视角，建图进程继续运行。
4. **先保存，再停止建图**。地图名可用英文字母、数字、下划线和短横线，最长 48 字符，首字符不能是短横线。同名文件不会被覆盖。点击「保存地图」，等页面显示本次保存的 YAML 路径。Nav2 同时在远端 `~/jdbot_ws/maps/` 写入同名 PGM。保存后仍可继续建图。
5. 「停止建图」会停车并关闭 Cartographer 和雷达，保留底盘和最后一帧预览。再次开始会建立一张新地图。关掉浏览器不会关闭服务。结束使用后在电脑执行以下命令关闭全部由服务启动的节点。

```bash
ssh pipro2@pipro2-spacemitk1xmusepiproboard.local '~/jdbot_ws/jdbot-k1-ros2/web/service.sh stop'
```

## 地图管理

地图预览由独立线程编码为 PNG，编码期间只保留最新一帧待处理地图。控制请求无需等待编码完成。停止任务时丢弃未完成的编码结果，避免旧图覆盖新任务。

点击页面顶部的「地图管理」打开地图列表。进入后方向键和 Q / E 不会驱动底盘，导航执行目标期间入口不可用。

- 按名称搜索，点击地图预览，查看尺寸、分辨率、原点和文件大小。预览支持 Nav2 保存的 8 位二进制 PGM，灰度 205 的未知区域显示为背景网格。预览和下载的图像上限为 16 MiB。
- 「选作导航地图」只切换到导航控制台并选中该地图。需再点击「启动导航」。正在建图时需先停止建图。
- 「下载 ZIP」导出 YAML 和图像，解压后将两个文件放在同一目录即可使用。
- 「重命名」同步更新 YAML 的图像引用。「移入回收站」确认后将文件对移动到地图目录的 `.trash/`，不再出现在导航列表中。可在「回收站」恢复并指定新名称，已有文件不会被覆盖。回收站不会自动清空。
- 导航包内置地图只读。只允许修改保存目录中独立的同名 YAML 和 PGM 文件对。导航服务运行期间请先停止导航再修改地图。

## 导航控制台

1. 如果正在建图，先保存地图并停止建图。点击「导航控制台」，选择地图。列表先显示 `~/jdbot_ws/maps/` 中的地图，再显示已安装的 `jdbot_navigation/map/` 地图。列表只识别文件名由英文字母、数字、下划线和短横线组成的 YAML，图像需存在于同一目录。外部复制地图后可点击「刷新」。
2. 在「导航参数文件」中选择 `jdbot_diff_mppi_theta.yaml`（默认 MPPI + Theta*）、`jdbot_diff_mppi_smac.yaml`（MPPI + Smac 2D）、`jdbot_diff_dev.yaml` 或 `jdbot_diff_rpp.yaml`，点击「启动导航」。导航运行期间参数锁定，需停止导航后才能切换。服务打开雷达，收到 `/scan` 后运行 `ros2 launch cartographer_lidar_odometry lidar_odometry.launch.py`。收到有效的 `/odom` 后，启动 `web_nav.launch.xml`，它包含 `jdbot_navigation/lidar_nav2.launch.py`，将地图和参数文件的完整路径分别传给 `map` 和 `params`。轮式底盘仍使用 `/odom_base`，不发布里程计 TF。激光里程计发布 `odom → base_footprint`，AMCL 发布 `map → odom`。
3. 等待地图和导航就绪，点击「初始位姿」。在地图空闲区域按下小车的实际位置，向车头方向拖动，松开后点击「确认初始位姿」。单击的默认方向是地图正 X 轴。选错位置可重新拖动或取消选点。网页向 `/initialpose` 发送位姿并等待新的 `/amcl_pose`。初始位置不能只凭默认坐标判断，请确认橙色激光点与地图中的墙壁等轮廓对齐。偏差明显时重新设置位置和朝向。
4. 点击「目标点」，同样拖动确定目标位置和到达朝向，点击「发送导航目标」才会调用 `/navigate_to_pose`。紫色线条表示 `/plan` 规划路径，绿色线条只显示当前目标的行驶轨迹。目标完成、取消或失败后清空轨迹，手动遥控不计入导航轨迹。页面显示剩余距离和完成、取消或失败状态。所选点落在地图外、未知区域或障碍物上时，请换一个位置。
5. 执行目标期间保持发出目标的标签页可见。按空格、Esc、停车按钮或「取消目标并停车」可取消任务。隐藏或关闭该标签页会请求停车，超过 2.5 秒没有该标签页的心跳也会取消目标。取消操作超时将关闭导航服务。网页停止指令无法代替硬件急停。
6. 「停止导航服务」退出 Nav2、激光里程计和雷达，保留底盘，之后可更换地图或重新建图。激光建图和导航不能同时运行。

**默认导航方案**　[MPPI + Theta*](../jdbot_navigation/config/jdbot_diff_mppi_theta.yaml) 为网页、未传 `params` 的 Web 请求和激光导航启动文件的默认配置。[MPPI + Smac 2D](../jdbot_navigation/config/jdbot_diff_mppi_smac.yaml) 仍可手动选择。两份文件互相独立，实际路径跟踪控制器均为 `nav2_mppi_controller::MPPIController`。默认方案使用 `nav2_theta_star_planner/ThetaStarPlanner`，全局地图为未知区边界增加膨胀代价。部分空旷直段更直，绕障转角可能更尖。见[两张地图的对照](../jdbot_navigation/experiments/theta_20261220/README.md)。

**RPP 调参**　后续优化统一修改 [jdbot_diff_rpp.yaml](../jdbot_navigation/config/jdbot_diff_rpp.yaml)。固定前视距离为 0.46 m，期望线速度为 0.42 m/s。速度平滑器过滤绝对值小于 0.03 rad/s 的转向指令。[实验快照](../jdbot_navigation/experiments/track_20261219/rpp_track.yaml) 保留初始设置。

仅 RPP 使用 [直线优先规划插件](../jdbot_straight_planner/src/planner.cpp)。每次规划先检查能否沿用同一目标的剩余路径，再尝试直连。直连受阻时，用 Smac 2D 搜索，再按原路径偏离连线最大的位置递归分段，拉直可通行段，给折角插入相切圆弧。插件复查整条路径的每一段和端点。若平滑后单次最大转角或累计转向增加，则退回通过净空检查的原路径。两者都不满足最低净空时，本次规划失败，交回 Nav2 处理。

| GridBased 参数 | 默认值 | 用途 |
| --- | --- | --- |
| `straight_clearance` | 0.38 m | 直连、分段拉直、圆弧和路径复用的中心净空 |
| `minimum_clearance` | 0.20 m | 原 Smac 路段的最低中心净空，至少为车体外接半径 |
| `corner_radius` | 0.65 m | 目标转弯半径，空间不足时缩小，低于 0.25 m 时不插弧 |
| `reuse_max_offset` | 0.06 m | 车身中心到旧路线的偏差上限，设为 0 可禁用复用 |
| `reuse_shortcut_gain` | 0.20 m | 直连可行且能节省超过此距离时，放弃旧绕行路线 |

净空按车身中心到障碍物、未知区域和边界计算，并额外计入半个栅格对角线。RPP 禁止规划穿越未知区域。路径复用限于相隔不足 2.5 秒、目标位置和朝向相同的规划请求，只在路径前 1.2 m 查找投影，裁去走过的部分，并对接入段和剩余整条路径重新检查净空。检查依赖当前全局代价地图，不能代替现场看护。

首次部署时，先停止导航和 Web 服务，再在车端编译插件。首次新增包后需重新启动 Web 以加载环境。

```bash
cd ~/jdbot_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select jdbot_straight_planner --cmake-args -DCMAKE_BUILD_TYPE=Release
```

之后只改 YAML 时，停止导航后更新参数即可，无需重新编译。以下命令只更新 RPP 文件，保留已安装的地图。

```bash
cd ~/jdbot_ws
install -m 644 jdbot-k1-ros2/jdbot_navigation/config/jdbot_diff_rpp.yaml \
  install/jdbot_navigation/share/jdbot_navigation/config/jdbot_diff_rpp.yaml
```

**未知区域**　对 Nav2 保存的三值 PGM，若原阈值会把灰色未知像素（205）解读成空闲区域，服务会在 `~/.cache/jdbot_web/navigation.yaml` 写入临时配置，将 `free_thresh` 设为 0.19 并指向原图。原 YAML 和 PGM 保持不变。选点会拒绝未知区域，路径规划仍使用导航包现有的 `allow_unknown` 配置。

**速度控制**　网页滑块只调节手动遥控速度。导航速度由 `jdbot_navigation/config/` 中选定的参数文件控制。自动执行目标期间禁止手动驱动。导航启动文件将速度平滑器和恢复行为的输出重映射至 `/jdbot_web/nav_cmd_vel`。C++ 节点只在本网页发出的目标被接受且仍有效时向 `/cmd_vel` 转发，取消后丢弃残留的减速输出。

## 独立运行导航

YAML 中的图像路径为相对路径，请将 YAML 和 PGM 放在一起。关闭网页服务释放底盘，按 [快速启动说明](../car-ydlidar-simple.md) 的导航步骤启动底盘、雷达和里程计，再通过 `map` 参数直接加载已保存地图，例如地图名为 `room_01` 时在小车上执行以下命令。无需复制进源码或重新编译导航包。

```bash
ros2 launch jdbot_navigation lidar_nav2.launch.py map:="$HOME/jdbot_ws/maps/room_01.yaml"
```

## 配置与访问范围

- 默认监听全部 IPv4 接口的 8080 端口。服务根据连接所用的小车地址和当前子网掩码检查来源，允许同一直接连接子网内的设备及本机回环访问。保留 Host 校验和写请求的同源检查。
- 换热点后让控制设备和小车接入同一网络，重新打开 <http://pipro2-spacemitk1xmusepiproboard.local:8080/>。无需因 IP 变化重启服务。若热点或设备不支持 mDNS，可在热点的已连接设备列表查看小车 IPv4 地址，使用 `http://小车当前IP:8080/`。若热点启用了客户端隔离，需允许设备间通信。小车重启后仍需重新启动服务。
- 网页没有登录验证。同一子网内可访问服务的设备都能遥控小车、启动导航和管理地图。仅在可信网络使用，不要向公网映射端口，同一时间由一人操作。
- 可选用 `JDBOT_BIND=127.0.0.1 ./run.sh` 只允许本机访问，或 `JDBOT_CLIENT=10.0.91.50 ./run.sh` 指定唯一的远端客户端。默认值为 `JDBOT_BIND=0.0.0.0`、`JDBOT_CLIENT=lan` 和 `JDBOT_PORT=8080`。可通过 `JDBOT_WS` 和 `JDBOT_MAPS` 指定工作区及地图目录。
- 脚本默认 `ROS_DOMAIN_ID=73`、`ROS_LOCALHOST_ONLY=1`，ROS 数据留在车上。若需同机用 ROS CLI 查看话题，先在该终端导出相同变量。HTTP 访问独立于 ROS 发现。请勿同时运行多个遥控程序。

## 更新与编译

电脑端进入本目录后可同步 Web 源码及 RPP、Theta* 配置。

```bash
tar czf - . | ssh pipro2@pipro2-spacemitk1xmusepiproboard.local 'mkdir -p ~/jdbot_ws/jdbot-k1-ros2/web && cd ~/jdbot_ws/jdbot-k1-ros2/web && tar xzf -'
scp ../jdbot_navigation/config/jdbot_diff_{rpp,mppi_theta,mppi_smac}.yaml pipro2@pipro2-spacemitk1xmusepiproboard.local:jdbot_ws/jdbot-k1-ros2/jdbot_navigation/config/
```

远端准备好仓库 [安装说明](../installation.md) 中的驱动、Cartographer 和 Nav2，以及 `libevent-dev libminizip-dev libpng-dev nlohmann-json3-dev pkg-config libyaml-cpp-dev`、`nav2_theta_star_planner`、`nav2_msgs`、`rclcpp_action` 和 `launch_xml`。在已编译过其余机器人包的工作区执行以下命令。静态文件也会在构建时安装。

```bash
cd ~/jdbot_ws
./jdbot-k1-ros2/web/service.sh stop
source /opt/ros/humble/setup.bash
colcon build --packages-select jdbot_navigation jdbot_web --cmake-args -DCMAKE_BUILD_TYPE=Release
./jdbot-k1-ros2/web/service.sh start
```

## 隔离测试

在已编译工作区根目录执行。测试使用独立的 ROS 域、回环接口、重映射的测试速度话题和临时的 ros2 替身，不启动真实驱动。覆盖默认速度、调速、原地转向、速度越界、超时停车、过期指令、跨站请求、地图预览与 ZIP 导出、重命名、回收站恢复、同名保护、建图与导航互斥、四种导航参数及非法文件名校验、激光里程计及 Nav2 启动顺序。

```bash
source install/setup.bash
/usr/bin/python3 jdbot-k1-ros2/web/test/smoke.py
```
