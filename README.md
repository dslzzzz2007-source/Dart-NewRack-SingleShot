# 2024分区赛飞镖架电控代码

机械臂wiki和相关资料：www.waveshare.net/wiki/RoArm-M1

机械臂串口指令说明：https://note.youdao.com/s/TyTToYP9

yaw轴步进电机接线：en+和en—不接，dir-和pul-接a板的gnd，pul+接pwm输出口，dir+接a板io输出口

组件库电机计圈的阈值需要从原本的0.3改为0.5，否则2006转的很快时会出现错误。



# 2024国赛飞镖架电控代码

| L\R                    | up             | mid                         | down            |
| ---------------------- | -------------- | --------------------------- | --------------- |
| up                     | comp           | 三分钟（手动控制screw+yaw） | yaw follow 自瞄 |
| mid(test arm,注意干涉) | arm1           | arm2                        | arm3            |
| down                   | shoot one time |                             | standby         |



- 摇杆内八发射一轮两发

  > update

- 比赛判断发射：（**比赛开始（读裁判系统）&& （激光测距 || 内八 || 检测到基地绿灯）**） || 内八
