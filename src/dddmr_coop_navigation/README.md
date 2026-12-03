# 双车协同运行

同一台机器内，使用同一个 ROS 域启动差速车和阿克曼车的车辆节点、协调节点和 Web。每辆车的定位与导航由本机进程代理启动。如果手动启动导航，传入与车型匹配的命名空间以及 `cooperative:=true planner:=grid`。车端速度仲裁节点发布 `/{robot}/cmd_vel`，底盘订阅该话题。模拟运行时，所有节点使用同一个 `/clock`。

```powershell
ros2 launch dddmr_coop_navigation coop_vehicle.launch.py robot:=diff_drive
ros2 launch dddmr_coop_navigation coop_vehicle.launch.py robot:=ackermann
ros2 launch dddmr_coop_navigation coop_coordinator.launch.py
ros2 launch web_control web_control.launch.py mode:=dual
```

分别在终端中运行这些命令。需要时传入 `use_sim_time:=true`，Web 启动前设置 `$env:USE_SIM_TIME = 'true'`。Web 双车模式通过本机回环地址访问。

## 双设备

- 差速车的本地域使用 26，阿克曼车使用 27，地面站协调域使用 25。
- 车端定位、导航、速度仲裁、进程代理和驱动统一使用 Fast DDS 及 `fastdds_vehicle_shm.xml`。通过 `FASTRTPS_DEFAULT_PROFILES_FILE` 加载该配置。每台车分别用相应的 `dds_router_diff_drive.yaml` 或 `dds_router_ackermann.yaml` 启动支持 v5.0 配置的 DDS Router。
- 车端配置文件可通过 `coop_vehicle.launch.py config:=...` 传入。按实车填写 `chassis.package`、`chassis.launch_file`、`imu.package`、`imu.launch_file`、`lidar.package` 和 `lidar.launch_file`，需要的固定启动参数写在对应的 `.args` 列表。
- 两车与地面站使用同一版本的本地地图。默认车端地图根目录为 `/home/robot/map`，每张地图使用自己的目录。Web 只从地面站磁盘加载静态地图。跨机配置仅转发允许列表中的话题和服务。
- 车端权限有效期由单调时钟检查。协同运动失去协调消息时，车辆停止并等待显式恢复。恢复后核对里程计、定位和车端状态，再恢复任务。
