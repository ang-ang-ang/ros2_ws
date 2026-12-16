// Read factory calibration through librealsense. No pipeline/start/reset/write.
#include <librealsense2/rs.hpp>
#include <iomanip>
#include <iostream>
#include <stdexcept>

int main() {
  try {
    rs2::context context;
    std::cout << std::setprecision(17) << "[";
    bool first = true;
    for (auto device : context.query_devices()) {
      if (std::string(device.get_info(RS2_CAMERA_INFO_NAME)).find("D405") == std::string::npos) continue;
      rs2::stream_profile color, depth;
      float depth_scale = 0;
      for (auto sensor : device.query_sensors()) {
        if (auto depth_sensor = sensor.as<rs2::depth_sensor>()) depth_scale = depth_sensor.get_depth_scale();
        for (auto profile : sensor.get_stream_profiles()) {
          auto video = profile.as<rs2::video_stream_profile>();
          if (!video || video.width()!=640 || video.height()!=480 || profile.fps()!=15) continue;
          if (profile.stream_type()==RS2_STREAM_COLOR && profile.format()==RS2_FORMAT_RGB8) color=profile;
          if (profile.stream_type()==RS2_STREAM_DEPTH && profile.format()==RS2_FORMAT_Z16) depth=profile;
        }
      }
      if (!color || !depth) throw std::runtime_error("640x480@15 RGB8/Z16 profiles unavailable");
      auto ex = depth.get_extrinsics_to(color);
      if (!first) std::cout << ",";
      first=false;
      std::cout << "{\"serial\":\"" << device.get_info(RS2_CAMERA_INFO_SERIAL_NUMBER)
        << "\",\"source\":\"librealsense_factory_profile\",\"depth_scale_m\":" << depth_scale
        << ",\"from\":\"depth_optical\",\"to\":\"color_optical\",\"translation_unit\":\"m\",\"R_row_major\":[";
      for (int i=0;i<3;++i) for (int j=0;j<3;++j) {
        if (i || j) std::cout << ",";
        std::cout << ex.rotation[j*3+i];
      }
      std::cout << "],\"translation\":[" << ex.translation[0] << "," << ex.translation[1] << "," << ex.translation[2] << "]}";
    }
    std::cout << "]\n";
  } catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 1; }
}
