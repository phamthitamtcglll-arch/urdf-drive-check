# urdf-drive-check

Check a differential drive before starting physics. Compare the **wheel collision centers** with Gazebo Sim DiffDrive settings or ros2_control controller YAML across one or more axles, even with rotated joint frames and axial offsets.

[Try the four ROS 2 checks in Colab](https://colab.research.google.com/github/phamthitamtcglll-arch/diffdrive-motion-tests/blob/main/docs/ros2-checks.ipynb) · [Notebook source](https://github.com/phamthitamtcglll-arch/diffdrive-motion-tests/blob/main/docs/ros2-checks.ipynb)

*Chạy thử cả bốn công cụ bằng dữ liệu mẫu, không cần cài ROS.*

## Chạy nhanh · Tiếng Việt

Từ thư mục repo, dùng môi trường ảo Python 3.10 trở lên. Ví dụ cuối cố ý khai báo vệt bánh 0,50 m thay cho 0,40 m. Kết quả mong đợi là lỗi `TRACK`, mã thoát 1.

```sh
python -m pip install ".[xacro,control]"
drivecheck examples/pair.urdf --json
drivecheck examples/rover.urdf --controller examples/drive.yaml --json
drivecheck examples/rover-gz.urdf
drivecheck examples/pair.urdf.xacro --xacro
drivecheck examples/pair.urdf.xacro --xacro --arg track:=0.5
```

Chỉ dùng `--xacro` với tệp đáng tin cậy. Xacro có thể đọc tệp khác và tính biểu thức. Cài bằng `python -m pip install .` nếu chỉ dùng URDF với Gazebo. Ví dụ bốn bánh kiểm tra hai trục, mỗi trục rộng 0,40 m. Thêm `--controller-name ten_bo_dieu_khien` nếu khóa YAML khác mặc định. Các mô hình tự tạo chỉ dùng để kiểm tra tĩnh.

## Quickstart · English

In a clean Python 3.10+ virtual environment, from this checkout:

```sh
python -m pip install ".[xacro,control]"
drivecheck examples/pair.urdf
drivecheck examples/rover.urdf --controller examples/drive.yaml --json
drivecheck examples/rover-gz.urdf --json
drivecheck --xacro examples/pair.urdf.xacro --arg track:=0.40 --json
python -m unittest discover -s tests -v
```

The examples should report a 0.40 m track and 0.08 m radii on every axle. Change the override to `track:=0.50` to reproduce a TRACK failure. The synthetic models are static fixtures only. The CLI needs no ROS installation for plain URDF. Xacro includes and package lookup may need a sourced ROS environment. Expand only trusted Xacro files.

## Kiểm tra tốc độ / Wheel speed budget

Trên nhánh `main`, dùng `--twist V W` để kiểm tra vận tốc tiến (m/s) và tốc độ quay thân (rad/s) theo giới hạn vận tốc khớp URDF. Ví dụ đầu yêu cầu 1,5 rad/s ở bên trái và 3,5 rad/s ở bên phải. Ví dụ sau vượt giới hạn 4 rad/s ở cả hai bánh phải và trả mã 1.

```sh
drivecheck examples/rover.urdf --controller examples/drive.yaml --twist 0.20 0.40 --json
drivecheck examples/rover-gz.urdf --twist 0.32 0.40
```

From the source checkout, pass a constant body velocity to compute wheel rates. With configured track L and calibrated radii r, left speed is (V − W L/2)/r_left and right speed is (V + W L/2)/r_right. JSON gives signed `required_rad_s` and positive `limit_rad_s` per joint. Missing or invalid URDF velocity limits return 2. The check assumes ideal differential kinematics. It does not predict skid, acceleration limits, torque, controller saturation or actual hardware performance. For CI, use the Action from a reviewed commit containing this feature and set `twist: '0.20 0.40'`. Version v0.1.0 predates this input.

### Reproduce the upstream DiffBot check

After installing both extras, run `python integration/diffbot.py` with network access. It fetches five SHA-256-verified files from a [pinned ROS 2 control demo](https://github.com/ros-controls/ros2_control_demos/tree/a4089b736c756065703333389818d1dba20c555e/example_2), resolves package includes in a temporary directory and runs the installed CLI. No third-party model is bundled.

The demo places the named left wheel at Y = −0.05 m and the right at +0.05 m. Their separation matches the configured 0.10 m. The checker flags only the side convention under [REP 103](https://github.com/ros-infrastructure/rep/blob/master/rep-0103.rst). An extra command of 0.03 m/s requires 2 rad/s at the 0.015 m radius, above both declared 1 rad/s limits. The integration test expects those diagnostics. It checks interpretation of a specific revision, without running hardware or asserting an upstream defect or endorsement.

## GitHub Action

Add these steps on a Linux runner. Pin actions to reviewed commit SHAs for reproducible use. Set job permissions to `contents: read`. For trusted Xacro also install `xacro==2.1.1` into the selected Python environment and set the input `xacro: 'true'`. Use expanded URDF for untrusted pull requests. Never run untrusted expansions with secrets.

```yaml
- uses: actions/checkout@v4
  with:
    persist-credentials: false
- uses: actions/setup-python@v5
  with:
    python-version: '3.13'
- run: python -m pip install "PyYAML>=6.0.2,<7"
- uses: phamthitamtcglll-arch/urdf-drive-check@v0.1.0
  with:
    model: description/robot.urdf
    controller: config/controllers.yaml
    controller-name: diff_drive_controller
    tolerance: '0.001'
```

## Phạm vi / Contract

Choose one source of settings per invocation.

- **Gazebo** uses one robot-level [DiffDrive plugin](https://gazebosim.org/api/sim/8/classgz_1_1sim_1_1systems_1_1DiffDrive.html) with explicit `left_joint` and `right_joint` elements repeated for each wheel, plus one positive `wheel_radius` and `wheel_separation`. Omit both controller inputs and the PyYAML installation step in the Action.
- **ros2_control** uses `--controller FILE` to select [Jazzy diff_drive_controller](https://control.ros.org/jazzy/doc/ros2_controllers/diff_drive_controller/doc/userdoc.html) parameters instead of the Gazebo plugin. Supply a single top-level key (default `diff_drive_controller`) containing `ros__parameters`, as in [drive.yaml](examples/drive.yaml). Set both wheel name arrays, radius and separation. Comparisons use dimensions after positive side-specific radius and separation multipliers. Intentional calibration offsets may require a larger tolerance. YAML aliases, wildcard resolution, parameter file merging and launch substitutions are outside scope. This is a static consistency check, not a controller startup test.

Both profiles require equal numbers of distinct left and right joints. Each wheel is a direct child of a common parent (X forward, Y left, Z up) with one cylindrical collision. The checker sorts each side by decreasing X, pairs corresponding wheels and reports `measured.axles` front to rear. Single-axle JSON retains the original `left`, `right` and `track_m` fields. The profile assumes straight parallel wheel rows. Meshes, intermediate suspension links, Gazebo Classic and staggered layouts are unsupported.

| Code | Inspect |
|---|---|
| AXIS / CYLINDER | Joint unit vector along +Y and cylinder local Z parallel to parent Y after fixed-axis RPY rotation. Vector tolerance 1e-4. |
| TRACK / SIDE | Absolute Y separation (`track_m`) and signed left minus right Y (`signed_y_m`) are tested separately. |
| SPEED | Absolute wheel speed exceeds the URDF joint velocity limit for the requested twist. |
| HEIGHT / STAGGER / ECCENTRIC | Differences in Z and X, or a collision center displaced perpendicular to the axle. |
| RADIUS | Each cylinder radius versus plugin radius. |
| TYPE / INERTIAL / PLUGIN | Continuous joint, positive wheel mass, presence of inertia element and plugin filename. |
| ROW / OVERLAP | Inconsistent lateral position along a row or indistinguishable axle X coordinates. |
| CONTROL / COMMAND / FEEDBACK | One ros2_control declaration per wheel, velocity command and position state (velocity if `position_feedback: false`). Open loop skips state checks. |

Linear checks use absolute `--tol` in metres (default 0.001). The center is joint translation plus the joint-rotated collision translation. Visuals do not determine contact. This complements [urdfdom](https://index.ros.org/p/urdfdom/) and [urdf-validator](https://pypi.org/project/urdf-validator/). Use separate checks for tree validity, tensor validity and dynamics.

Exit **0** = profile passed, **1** = mismatch, **2** = input error or unsupported profile. JSON reports `exit_code`, `measured` and `issues`. An input error stops inspection and can mask further issues.

MIT covers the original code, docs and fixtures. Optional Xacro and PyYAML are installed separately under their own licenses. See [changes](CHANGELOG.md), [contributing](CONTRIBUTING.md) and [report a problem](https://github.com/phamthitamtcglll-arch/urdf-drive-check/issues/new/choose).
