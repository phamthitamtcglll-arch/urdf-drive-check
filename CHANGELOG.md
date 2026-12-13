# Changelog

## Unreleased

- Fix duplicate TRACK reports on a swapped left/right pair. `track_m` is now a nonnegative separation. Read `signed_y_m` for the previous signed quantity.
- Check requested wheel speeds against URDF limits with CLI `--twist` and Action input `twist`. Exercise the installed CLI against a pinned Jazzy DiffBot demo.
- Tách lỗi quy ước trái–phải khỏi lỗi khoảng cách bánh. Kiểm tra giới hạn tốc độ từng khớp theo lệnh chuyển động.

## 0.1.0 · 2026-12-14

First public release. The CLI and composite GitHub Action compare cylindrical URDF wheel collisions against Gazebo Sim DiffDrive or a selected ros2_control diff_drive_controller parameter block. Supports trusted Xacro expansion, multiple paired axles, radius and separation multipliers, control interface checks, JSON diagnostics and explicit exit codes.

Bản đầu tiên kiểm tra hình học bánh xe trên nhiều trục, cấu hình Gazebo hoặc YAML của ros2_control và các giao diện khớp bánh. Đây là kiểm tra tĩnh. Xem README để biết phạm vi hỗ trợ.
