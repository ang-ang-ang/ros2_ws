RGB-D paired calibration evidence (schema 1)
session.json retains original sample names; rgbd_manifest.json gives ZIP paths.
images/: original colour PNGs. depth/: lossless uint16 PNG or float32 NPY,
plus per-pair JSON metadata. Load PNG with cv2.IMREAD_UNCHANGED and NPY with
numpy.load(..., allow_pickle=False). Never read depth from a preview JPEG.
Z_m = raw_depth * scale_m_per_unit; if scale is null, confirm device units first.
Depth is optical-axis Z, not Euclidean distance. Invalid values are preserved.
The depth and RGB pixels are in DIFFERENT optical frames and resolutions.
Use the stored depth CameraInfo and its raw/rectified geometry, then apply
p_color = T_color_depth @ p_depth before projection into RGB with its CameraInfo.
For rectified depth use R/P from CameraInfo and account for rectification when
transforming back to the original depth optical frame. Do not assume identity R.
Pairing is nearest acquisition timestamps within the recorded limit, not a
hardware synchronization guarantee. Keep the robot/board stationary when sampling.
Use the fitted colour intrinsics if assessing a new fit. For base-frame comparison,
compose the hand-eye G_T_C with the matching sample B_T_G. Depth has its own stamp;
only a colour-matched robot pose is saved, so moving-scene precision is not implied.
Report pixel error, depth/board plane residual and independent physical measurements
separately. These files do not establish absolute physical accuracy by themselves.
Historical RGB-only sessions are preserved; missing depth cannot be reconstructed.
MOCK images and parameters are simulations and must not be used on hardware.
