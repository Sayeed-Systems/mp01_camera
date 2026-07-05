"""
mp01_camera — MP-01 stereo camera acquisition subsystem.

This package is responsible for:
- Acquiring stereo imagery from hardware.
- Normalizing stereo layouts.
- Managing stereo camera hardware lifecycle.
- Publishing standardized stereo image data.
- Reporting camera health.

It does NOT perform depth estimation, disparity, rectification,
calibration computation, obstacle detection, SLAM, or any perception.
"""
