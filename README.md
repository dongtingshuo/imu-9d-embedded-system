# IMU 9-DOF Embedded System

基于 STM32G431RBT6 的九轴姿态解算模块，集成三轴加速度计、三轴陀螺仪与三轴磁力计，完成九轴数据融合并输出欧拉角、四元数等姿态数据。

演示视频：<https://www.bilibili.com/video/BV1wr42157nD/?vd_source=4c57166c6142504cc135c2135bf9844e>

## Features

- 九轴数据融合（可切换六轴/九轴）
- 欧拉角、四元数、世界加速度等多种输出模式
- USB CDC 虚拟串口输出，支持 VOFA+ 上位机波形查看
- 命令行配置与参数校准（Flash 掉电保存）

## Hardware

- MCU: STM32G431RBT6
- IMU: LSM6DS3TR (acc + gyro)
- Magnetometer: LIS2MDLTR

![image](https://github.com/EggplantPotatoes/imu_9_DSF/assets/50572578/81d70610-ca30-4474-98a4-0b7b2ccd1acf)

USB Type-C 供电，提供多路 IO 与 UART 扩展接口。

![image](https://github.com/EggplantPotatoes/imu_9_DSF/assets/50572578/42123883-c483-435f-9e5f-e63b25e9fec9)

## Software

- STM32CubeMX 生成底层驱动
- STM32CubeIDE 开发与编译
- TIM2 1 ms 采样，融合频率 1000 Hz
- 坐标系 ENU（X 北、Y 东、Z 天），注意地磁轴向需校准

## Usage

USB 连接后会出现 COM 口，可用串口工具或 VOFA+ 查看输出。

### 校准指令

- 六轴校准：`cmd cali a+g`
- 地磁校准：`cmd cali mag`

### 输出模式

- `cmd output euler`
- `cmd output quaternion`
- `cmd output earth_a`
- `cmd output acc`
- `cmd output gyro`
- `cmd output mag`
- `cmd output acc_gyro_mag`

### 输出频率

- `cmd freq 10` 代表 10 ms 输出一次（不保存）

如需重置校准数据：`cmd restore`。

## Project Structure

```
Doc/                 Datasheets and module docs
source_code注释版/    STM32CubeIDE project
```

## Build

使用 STM32CubeIDE 打开 `source_code注释版/IMU_9` 工程后直接编译与下载。

## License

MIT. See [LICENSE](LICENSE).
