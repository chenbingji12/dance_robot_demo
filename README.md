# 舞蹈机器人上位机程序（ROS 2 节点）

舞蹈机器人上位机 ROS 2 节点集合，涵盖音乐节拍检测（music_beat_node）、音乐识别与播放、光流（optical_flow_node）、视觉适配（vision_adapter_node）、语音串口（voice_uart_node）、STM32 串口通信（stm32_uart_node）以及演出调度（show_manager_node）等，实现多模态感知与舞蹈动作编排。

## 效果演示

### 演示一：实物机器人比赛现场（完整 7 分 35 秒）

<table>
<tr>
<td><img src="docs/part1.gif" width="150"></td>
<td><img src="docs/part2.gif" width="150"></td>
<td><img src="docs/part3.gif" width="150"></td>
<td><img src="docs/part4.gif" width="150"></td>
</tr>
<tr>
<td><img src="docs/part5.gif" width="150"></td>
<td><img src="docs/part6.gif" width="150"></td>
<td><img src="docs/part7.gif" width="150"></td>
</tr>
</table>

### 演示二：Webots 仿真环境

![Webots 仿真](docs/demo2.gif)

### 演示三：实物机器人结构特写

![结构特写](docs/demo3.gif)

### 演示四：实物机器人动作展示

![动作展示](docs/demo4.gif)

## 说明

动图用于快速预览；完整的 ROS 2 上位机与 STM32 下位机代码见对应仓库。
