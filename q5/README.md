# M0601C-111 小数转速扩展 V2

标准温度传感器版本，基于原厂 3433220615N 镜像。仓库提供 Q5 扩展的 C 和汇编源码，原厂控制核心仍为二进制。D6 请求与反馈均按 1/32 rpm 编码，0.25 rpm 对应 8。编码分辨率不能代表实际带载精度。

## 离线构建与验证

从仓库根目录执行。需要 Python 3、Arm GNU Toolchain 和 Python 的 unicorn 包。构建脚本会先核对原厂镜像 SHA-256。保留 --feedback 才会生成小数反馈版。

```sh
cd q5
mkdir -p build
python3 tools/m0601/build.py ../firmware/M0601C_stock_backup.bin build/M0601C_Q5_FB.bin --feedback
python3 tools/m0601/verify.py ../firmware/M0601C_stock_backup.bin build/M0601C_Q5_FB.bin
```

本次输出 17108 字节，SHA-256 为 `fd73c448b6a043e6ccc529293ae877573fc8792381bb6d29d3f4491f3d220f65`。输出文件供电机使用，不能刷入主板。模拟验证不会连接设备。

## C++17 上位机

在 q5 目录中执行以下命令。Unix 平台还会运行 UDP 本机回环。

```sh
cmake -S examples/m0601_q5 -B build/cpp
cmake --build build/cpp
ctest --test-dir build/cpp --output-on-failure
```

[协议与接入指南](examples/m0601_q5/README.md) 包含 F407 和 H750 的 UDP 指令、有效掩码、反馈解析及串口帧格式。示例内附测试向量。指南中的完整工程路径指另行交付的 ETHCTL 工程，本目录不含主板固件、网页服务或学生实验资料。

## 台架工具

tools/m0601 下的 bench_v2.py 和 repeat.py 会驱动电机，report_v2.py 用于分析记录。脚本按 macOS 串口 /dev/cu.usbserial-0001 和 ID 1 编写。仅限物理隔离、架空固定的单轮台架，运行前核对串口、急停和供电。切勿在多轮共线时升级。
