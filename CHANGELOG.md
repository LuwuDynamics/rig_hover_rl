# Changelog

## 3.8.9 · 2026-12-10

### 中文

- RL 平衡时，如果速度误差积分持续偏大且没有主动移动或摇杆指令，控制器会自动微调俯仰平衡零位（最高 ±12°），并在本次开机期间保持。用于消除个别机器因加速度计板级零偏或重心公差导致的持续单向溜车和反向遥控吃力。
- 直立与稳定判定、起步过渡、站稳提示和机身动作同步使用修正后的俯仰平衡零位；主动移动未稳定到位前、旋转、遥控、动作播放、单轮测试和顶墙受阻期间暂停微调，正常机器保持零位不变；同时修复停车稳定等待期间新下发 1–2 cm 短距离移动指令被清零的问题。

### English

- While balancing in RL mode without active move commands or joystick input, Hover gradually trims its pitch balance zero (up to ±12°) when a sustained speed-error integral persists, and keeps the trim for the rest of the power cycle. This resolves continuous one-way drift and weak reverse response on units with larger accelerometer zero-g offset or center-of-mass variation.
- Upright/stability checks, startup handover, stand-ready cues, and body gestures use the trimmed balance zero. Trimming pauses until move targets settle (or are cancelled/stopped) and during rotation, joystick control, gestures, wheel-motor tests, and obstacle stalls, leaving nominal units unchanged; new short (1–2 cm) move commands issued right after a stop are also preserved instead of cleared during the stop-settle window.

## 3.8.8 · 2026-11-30

### 中文

- 开机检查头部舵机（ID 3）和两台轮毂电机，兼容轮毂 ID 1/2 和 11/21。确认三者都有反馈后才允许进入平衡。
- 开机自检超时后播放故障语音。根据已保存的轮毂编号提示缺少的电机 ID，无法确定编号时播放通用提示。故障语音播完后再继续配网或校准。

### English

- At startup, Hover checks the head servo (ID 3) and both wheel motors. It supports wheel IDs 1/2 and 11/21 and enables balancing once all three devices respond.
- If the startup check times out, Hover announces the fault. It uses saved wheel IDs to identify a missing motor and plays a general alert when the ID is unknown. The alert finishes before Wi-Fi setup or calibration continues.

## 3.8.7 · 2026-11-30

### 中文

- 检测到左右轮电机后，轮速反馈的轮询周期从约 39 毫秒缩短到 19.5 毫秒。任一轮超过 1 秒未回应时，重新扫描支持的电机 ID。
- RL 平衡控制按实际轮速反馈间隔调整滤波，并调整了低速时克服电机静摩擦的补偿。
- 检测到持续高频颤振时，逐步降低两轮同向的力矩响应和静摩擦补偿。机身倾角超过 12° 时保留当前衰减量。

### English

- Once both wheel motors are detected, Hover polls each wheel about every 19.5 ms, up from once every 39 ms. If either wheel stops responding for more than a second, Hover scans the supported motor IDs again.
- The RL balance controller adjusts wheel-speed filtering to the time between readings and uses revised static-friction compensation at low speeds.
- When Hover detects sustained high-frequency chatter, it gradually reduces the torque response shared by both wheels and the static-friction compensation. It holds the current attenuation when body tilt exceeds 12°.

## 3.8.6 · 2026-11-27

### 中文

- 平衡时，普通转头指令以最高 90°/秒平滑执行。转头期间及结束后的 0.35 秒内，RL 控制器按 36.6 mm 轮距和左右轮速差估算机身转速，减少头部运动对平衡控制的干扰。
- 姿态计算补偿头部 IMU 的安装倾角。机器人安静站稳后会逐步校正安装倾角和俯仰、横滚陀螺仪零偏。
- 开机时重新初始化 IMU，优先同步读取加速度和角速度。同步模式不可用时，改用数据就绪标志读取新样本。

### English

- While balancing, Hover executes ordinary head turns at up to 90°/s. During a turn and for 0.35 seconds afterward, the RL controller uses the difference in wheel speeds and the 36.6 mm wheel track to estimate body yaw rate and reduce interference from head motion.
- Attitude estimation now accounts for the head IMU mounting angle. Once Hover is balancing quietly, it gradually refines the mounting angle and the pitch and roll gyroscope biases.
- At startup, Hover reinitializes the IMU and tries synchronized accelerometer and gyroscope reads. If synchronized sampling is unavailable, it uses the data-ready flags to read fresh samples.

## 3.8.5 · 2026-11-27

### 中文

- 设备启动时，以及联网后唤醒或开始聊天时，会检查绑定状态。确认解绑后显示绑定二维码并保留已保存的 Wi-Fi。修正已绑定设备因 OTA 占位地址再次显示绑定页的问题。
- 缩小 MCP 工具清单，为分页预留空间。串口日志会记录每页的工具数量、字节数和下一页游标，方便排查语音控制问题。
- 轮毂测试工具 self.robot.motor11 和 self.robot.motor21 合并为 self.robot.motor_test，通过 id=11 或 id=21 选择电机。

### English

- Hover checks its binding status at startup and when a voice session starts while online. After unbinding, it shows the binding QR code and keeps the saved Wi-Fi network. A placeholder OTA URL no longer sends an already-bound device back to the binding screen.
- The MCP tool list is smaller and leaves space for pagination. Serial logs report the tool count, byte count and next cursor for each page to help diagnose voice control issues.
- The wheel test tools self.robot.motor11 and self.robot.motor21 have been merged into self.robot.motor_test. Pass id=11 or id=21 to select the motor.

## 3.8.4 · 2026-11-27

### 中文

- 配网二维码显示时，轻触头部只摇头，动作结束后二维码仍可扫描。配网期间的单击和双击均不播放触摸音效。
- IMU 校准完成或读数中断后恢复时，使用当前加速度重新确定机身姿态。连续摆正满 1.5 秒才进入平衡，中断前的时间不计入。
- 站稳提示音现在与 RL 接管过程同步。机身持续稳定时，接管完成即触发音效。如果还在晃动，就等站稳后再响。提示音可以叠加在配网语音上。

### English

- While the Wi-Fi setup QR code is on screen, tapping the head shakes it and keeps the code available to scan throughout the gesture. Single and double taps are silent during setup.
- After IMU calibration or a gap in sensor readings, Hover uses the current accelerometer reading to recover its tilt. It enters balance after 1.5 continuous seconds upright. Time before an interruption does not count.
- Hover now checks stability during the RL controller handover. If the robot stays steady, the chime triggers when handover completes. If it is still moving, the chime waits until it settles. The chime can play over Wi-Fi setup speech.
