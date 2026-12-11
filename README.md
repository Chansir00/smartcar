# 2025 全国大学生智能汽车竞赛 · 极速光电龙芯组（SmartCar）

基于 **龙芯 2K0300（LoongArch）** 国产嵌入式开发板的智能汽车视觉感知与运动控制系统，包含定制 Linux 内核部署、龙芯架构 OpenCV 交叉编译、赛道视觉处理与模糊 PID 闭环控制实现。

---

## 目录结构

```text
smartcar/
├── libraries/              # 逐飞底层驱动与外设组件库
│   ├── zf_common/          # 公共定义与基础工具
│   ├── zf_components/      # 常用软件组件
│   ├── zf_device/          # 传感器、摄像头与外设设备驱动
│   └── zf_driver/          # 底层硬件接口驱动
├── project/
│   ├── code/               # 核心算法源码（图像处理、控制与模糊 PID）
│   ├── user/               # 主程序入口与用户配置
│   ├── out/                # 交叉编译输出目录
│   ├── key_launcher.cpp    # 按键启动辅助工具
│   └── socket_r.cpp        # Socket 通信调试工具
└── log.md                  # 调试与迭代记录
```

---

## 龙芯 2K0300 开发板环境配置

### 1. 配置 Wi-Fi 与 SSH

编辑开机启动脚本 `/etc/rc.local`，配置需要自动连接的 Wi-Fi 热点名称与密码，确保板卡开机后可通过 SSH 远程连接与调试：

```bash
vi /etc/rc.local
```

### 2. 编译与更新 Linux 内核

将修改并编译完成的内核镜像拷贝至开发板 `/boot/vmlinuz`，执行同步后重启生效：

```bash
cp vmlinuz /boot/vmlinuz
sync
reboot
```

### 3. 编译与配置龙芯架构 OpenCV

完成 LoongArch 交叉编译后，将 OpenCV 动态库路径写入系统链接器配置并刷新缓存：

```bash
vi /etc/ld.so.conf.d/opencv.conf   # 添加 OpenCV lib 路径（部分环境位于 /dev/ld.conf.d/opencv.conf）
ldconfig
```

### 4. CMake 交叉编译与运行

使用项目中的 `CMakeLists.txt` 指定龙芯交叉编译工具链，生成可执行二进制文件后部署至开发板运行即可。

---

## 团队贡献者

- [@Chansir00](https://github.com/Chansir00) — 系统框架搭建、龙芯 Linux 内核与 OpenCV 环境部署、主控与视觉算法迭代
- [@WwWv0v](https://github.com/WwWv0v) — 模糊 PID 参数优化与摄像头位姿标定调试
