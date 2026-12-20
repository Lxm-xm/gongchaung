# 低速直行联调

基于 a076f27。测试构建将底盘平移指令限制为 300 mm/s，保留 15° 航向保护。普通构建仍为 600 mm/s。限速针对平移指令，单轮转速还受转向修正影响。

```bash
cmake -S . -B build/slow -G Ninja -DCMAKE_TOOLCHAIN_FILE=cmake/gcc-arm-none-eabi.cmake -DCMAKE_BUILD_TYPE=Release -DLOW_SPEED_TEST=ON
cmake --build build/slow
arm-none-eabi-objcopy -O ihex build/slow/gongxun_v4.elf build/slow/gongxun_v4-300.hex
```

两种构建均每 100 ms 发送一次 0x8A，复用现有位置查询。小端载荷为 `<I4i4h4BH`，依次为 MCU 毫秒计时、四轮累计位置、四轮最近下发 RPM、四轮位置回包计数低 8 位、平移上限。轮序为左前、右前、左后、右后。原始右侧符号与前进方向相反。

上位机工作区的 `./full_run.sh slow-check` 只监听串口。核对供电、固件限速及四轮数据后，现场另行确认安全才可使用 `./full_run.sh slow-500`。它只前进 500 mm，起点以 START 清零时为准，无动态避障，不自动返回。日志中 Wheels 保留原始值，wheel_rpm 按相邻位置差和 MCU 时间估算转速，统一前进为正。编码器不能测出轮胎相对地面的滑移，需另量实际位移和横偏。
