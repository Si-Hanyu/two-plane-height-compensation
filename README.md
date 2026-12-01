# 双平面手眼标定高度补偿

Python 3.10，版本见 `VERSION`。两个参考高度分别拟合像素到机械臂 XY 的仿射矩阵，再沿像素射线计算指定高度或倾斜平面的坐标。

## 目录

| 文件或目录 | 内容 |
| --- | --- |
| `main.py` | 双高度手眼标定、像素射线计算、指定平面的坐标换算 |
| `cli.py` | 读取标定与查询 JSON，导出矩阵和机械臂坐标 |
| `examples\calibration.json` | 两个参考高度及插值、外推、倾斜平面查询示例 |
| `test_height_compensation.py` | 坐标计算、输入检查与命令行测试 |
| `verify_synthetic.py` | 仿真验证不同高度和倾斜平面的坐标换算 |
| `plot_calibration_trajectory.py` | 绘制双高度标定轨迹 |
| `two_plane_ray_verification.png` | 双平面高度补偿验证结果图 |
| `eye_to_hand_height_trajectory.png` | 两个高度的标定轨迹示意图 |
| `requirements.txt` | Python 依赖清单 |
| `requirements.lock.txt` | 验证使用的依赖版本 |

## 安装与运行

在项目目录打开 PowerShell：

```powershell
py -3.10 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.lock.txt
.\.venv\Scripts\python.exe cli.py --input examples\calibration.json --output output\mapping.json
.\.venv\Scripts\python.exe verify_synthetic.py
.\.venv\Scripts\python.exe plot_calibration_trajectory.py
.\.venv\Scripts\python.exe -B -m unittest discover -v
```

示例在 Z=50 mm 时，将像素 `(100, 200)` 映射为机械臂坐标 `(124, 248, 50)` mm。输出中的 `matrix_xy` 为 2×3 仿射矩阵，满足 `[X,Y] = matrix_xy × [u,v,1]`；`plane` 按 `[a,b,c,d]` 表示平面 `aX+bY+cZ+d=0`。参考点和查询像素使用同一图像坐标，机械臂坐标与高度统一使用 mm。

`verify_synthetic.py` 将误差按 400 mm 参考跨度换算成百分比，输出 `output\verification.json` 和验证图。最大误差小于 0.08% 时返回退出码 0。

本次示例的图片和计算结果保存在 `examples\results`。
