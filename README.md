# 3ws-ros

3輪独立ステアリングロボットのROS 2用ワークスペースです。  
RViz上でロボットモデルを表示し、WASD操作による移動指令、3輪独立ステアの逆運動学、簡易オドメトリの確認を行えます。

---

## 概要

このリポジトリには、主に以下の2つのパッケージが含まれています。

- `otiss_description`
  - ロボットのURDF / Xacro
  - STLメッシュ
  - ロボットモデル表示用データ

- `otiss_control`
  - WASD操作ノード
  - 3輪独立ステアリング用の逆運動学ノード
  - 簡易オドメトリノード
  - RViz起動用launchファイル

---

## 動作環境

以下の環境を想定しています。

- Ubuntu 22.04
- ROS 2 Humble

---

## ディレクトリ構成

```text
src/
├── otiss_control/
│   ├── launch/
│   │   └── otiss_rviz_control.launch.py
│   ├── otiss_control/
│   │   ├── fake_odometry.py
│   │   ├── three_wheel_ik.py
│   │   └── wasd_teleop.py
│   ├── package.xml
│   └── setup.py
│
└── otiss_description/
    ├── meshes/
    │   ├── base_link.stl
    │   ├── steer_unit.stl
    │   └── wheel.stl
    ├── urdf/
    │   ├── otiss.urdf
    │   └── otiss.urdf.xacro
    ├── package.xml
    └── CMakeLists.txt
