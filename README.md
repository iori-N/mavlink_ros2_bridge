# mavlink_ros2_bridge

## QGroundControl と ROS 2 の接続

[ブリッジ本体](src/mavlink_bridge_node.cpp) が MAVLink の通信を担当する。起動は `ros2 launch mavlink_ros2_bridge mavlink_bridge.launch.py`。

- 経路は `/mav/mission`、現在の目標点は `/mav/mission_set_current` に配信する。
- 動作モードと手動入力は `/mav/modes` と `/mav/joystick` に配信する。
- GNSS の測位結果と経路追従ログを購読する。

ビルド前にこのリポジトリ直下で `git submodule update --init --recursive` を実行し、`include/c_library_v2` を取得する。経路が届かない場合は機体の駆動を停止した状態で `ros2 topic info /mav/mission` から配信元と購読先を確認する。
