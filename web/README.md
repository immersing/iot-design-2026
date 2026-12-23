# DeskGuard · 本地串口数字孪生监控台（Web UI）

> 零外部安装、零云端依赖，直接通过 ESP32-S3 USB 串口实时监控与控制座椅和学习空间状态。

## 一键启动（使用本机 PlatformIO 自带 Python）

> ⚠️ 启动前请先在 VS Code 中关闭 **Serial Monitor**（点 `Stop Monitoring`），避免串口占用冲突。

```powershell
& "$env:USERPROFILE\.platformio\penv\Scripts\python.exe" "C:\Users\19835\Desktop\iot-design-2026\web\server.py" --port COM10 --http-port 8765
```

启动后浏览器打开：**http://127.0.0.1:8765**

## 功能亮点
1. **2.5D 实时自习桌椅立体模型**：根据传感器数据动态显示空闲/学习中/暂离/占座/故障状态、桌面台灯明暗、噪声涟漪与 WS2812 灯环颜色；
2. **3D 姿态方块**：直接读取 `JS01 (MMA8451)` 三轴加速度 `(ax, ay, az)` 实时旋转；
3. **双向控制**：支持网页按钮一键发送 `scan` / `demo` / `real` / `status` / `selftest` 指令给 ESP32-S3；
4. **沙盘推演模式**：可一键切换全状态效果或用滑块模拟测试边界条件。
