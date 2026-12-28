#!/usr/bin/env bash
# 仅在单独的 Gazebo 练习场地里运行，从默认入口起步前启动。
set -eu
if [[ ${GZ_PARTITION:-} != training_b2_demo || ${ROS_DOMAIN_ID:-} != 96 ]]; then
  echo '请按 NAVIGATION_GUIDE.md 的封路练习设置两个终端，避免改动其他场地。'
  exit 1
fi
# 只管理本脚本创建的模型。退出或 Ctrl+C 时尝试移除。
remove_barrier() {
  gz service -s /world/training_room/remove --reqtype gz.msgs.Entity --reptype gz.msgs.Boolean --timeout 3000 --req 'name: "training_demo_barrier", type: MODEL' | grep -q 'data: true' || echo '未确认移除，结束本次仿真即可清空临时模型。'
}
echo '正在等第一条 /plan，请在另一个终端发目标。'
ros2 topic echo /plan nav_msgs/msg/Path --once --field header
sleep 1.4
# 两排箱子之间的横向临时障碍，场地文件保持原样。
box='<geometry><box><size>0.10 3.98 0.23</size></box></geometry>'
model="<sdf version='1.9'><model name='training_demo_barrier'><static>true</static><pose>1.9 0 0.115 0 0 0</pose><link name='link'><visual name='bar'>$box</visual><collision name='block'>$box</collision></link></model></sdf>"
if ! gz service -s /world/training_room/create --reqtype gz.msgs.EntityFactory --reptype gz.msgs.Boolean --timeout 3000 --req "sdf: \"$model\"" | grep -q 'data: true'; then
  echo '未确认生成路障，请检查是否使用专用场地。'
  exit 1
fi
trap remove_barrier EXIT
echo '临时封路 3 秒，观察机器人停车。'
sleep 3

# 模块作用总结
# 监听首次规划，在练习场地生成短时障碍，脚本退出时移除。没有向底盘发送任何指令。
