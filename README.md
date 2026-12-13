# urdf-drive-check

Check a Gazebo Sim differential drive before starting physics. Compare the **actual wheel collision centers** with the plugin configuration, even when joint frames are rotated or cylinders have axial offsets.

## Chạy nhanh · Tiếng Việt

Từ thư mục repo, dùng môi trường ảo Python 3.10 trở lên. Ví dụ cuối cố ý khai báo vệt bánh 0,50 m thay cho 0,40 m. Kết quả mong đợi là lỗi `TRACK`, mã thoát 1.

```sh
python -m pip install ".[xacro]"
drivecheck examples/pair.urdf --json
drivecheck examples/pair.urdf.xacro --xacro
drivecheck examples/pair.urdf.xacro --xacro --arg track:=0.5
```

Chỉ dùng `--xacro` với tệp đáng tin cậy. Xacro có thể đọc tệp khác và tính biểu thức. Cài bằng `python -m pip install .` nếu chỉ dùng URDF. Hai ví dụ tự tạo chỉ dùng để kiểm tra tĩnh. Khung xe tối giản không có quán tính để chạy mô phỏng.

## Quickstart · English

In a clean Python 3.10+ virtual environment, from this checkout:

```sh
python -m pip install ".[xacro]"
drivecheck examples/pair.urdf
drivecheck --xacro examples/pair.urdf.xacro --arg track:=0.40 --json
python -m unittest discover -s tests -v
```

The examples should report a 0.40 m track and two 0.08 m radii in JSON. Change the override to `track:=0.50` to reproduce a TRACK failure. Both synthetic models are static fixtures only. The CLI needs no ROS installation for plain URDF. Xacro includes and package lookup may need a sourced ROS environment. Expand only trusted Xacro files.

## GitHub Action

After checking out your model, add these steps on a Linux runner. Replace `main` with a reviewed commit SHA for reproducible use. Set job permissions to `contents: read`. For trusted Xacro also install `xacro==2.1.1` into the selected Python environment and set the input `xacro: 'true'`. Use expanded URDF for untrusted pull requests. Never run untrusted expansions with secrets.

```yaml
- uses: actions/checkout@v4
  with:
    persist-credentials: false
- uses: actions/setup-python@v5
  with:
    python-version: '3.13'
- uses: phamthitamtcglll-arch/urdf-drive-check@main
  with:
    model: description/robot.urdf
    tolerance: '0.001'
```

## Phạm vi / Contract

Use one robot-level [Gazebo Sim DiffDrive](https://gazebosim.org/api/sim/8/classgz_1_1sim_1_1systems_1_1DiffDrive.html) with explicit `left_joint`, `right_joint`, `wheel_radius` and `wheel_separation`. This profile requires explicit dimensions even where Gazebo supplies defaults. Convention in the common parent frame is X forward, Y left, Z up. Each wheel is a direct child with one cylindrical collision. Multiple axles, meshes, intermediate suspension links, Gazebo Classic and ros2_control YAML fall outside this profile.

| Code | Inspect |
|---|---|
| AXIS / CYLINDER | Joint unit vector along +Y and cylinder local Z parallel to parent Y after fixed-axis RPY rotation. Vector tolerance 1e-4. |
| TRACK / SIDE | Signed left minus right Y at the collision centers. Check joint names and separation. |
| HEIGHT / STAGGER / ECCENTRIC | Differences in Z and X, or a collision center displaced perpendicular to the axle. |
| RADIUS | Each cylinder radius versus plugin radius. |
| TYPE / INERTIAL / PLUGIN | Continuous joint, positive wheel mass, presence of inertia element and plugin filename. |

Linear checks use absolute `--tol` in metres (default 0.001). The center is joint translation plus the joint-rotated collision translation. Visuals do not determine contact. This complements [urdfdom](https://index.ros.org/p/urdfdom/) and [urdf-validator](https://pypi.org/project/urdf-validator/). Use separate checks for tree validity, tensor validity and dynamics.

Exit **0** = profile passed, **1** = mismatch, **2** = input error or unsupported profile. JSON reports `exit_code`, `measured` and `issues`. An input error stops inspection and can mask further issues.

MIT covers the original code, docs and fixtures. Optional Xacro is separately installed under its own license. See [contributing](CONTRIBUTING.md).
