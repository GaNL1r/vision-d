cmake_minimum_required(VERSION 3.16)

add_library(tools OBJECT 
    exiter.cpp
    extended_kalman_filter.cpp
    ransac_sine_fitter.cpp
    img_tools.cpp
    math_tools.cpp
    plotter.cpp
    trajectory.cpp
    recorder.cpp
    jsonl_recorder.cpp
    frame_telemetry_sink.cpp
    gimbal_sweep_trajectory.cpp
    logger.cpp
    pid.cpp
    crc.cpp
)

# 独立录像组件只依赖 OpenCV；不强制所有 tools 使用者链接 VideoWriter。
add_library(async_video_recorder STATIC async_video_recorder.cpp)
target_link_libraries(async_video_recorder PUBLIC ${OpenCV_LIBS})
