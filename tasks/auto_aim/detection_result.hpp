#ifndef AUTO_AIM__DETECTION_RESULT_HPP
#define AUTO_AIM__DETECTION_RESULT_HPP

#include <chrono>
#include <list>

#include "tasks/auto_aim/armor.hpp"

namespace auto_aim
{
// 跨相机检测结果只承载观测数据，由 Tracker 消费，不依赖采集设备。
struct DetectionResult
{
    std::list<Armor> armors;
    std::chrono::steady_clock::time_point timestamp;
    double delta_yaw;
    double delta_pitch;

    DetectionResult & operator=(const DetectionResult & other)
    {
        if (this != &other) {
            armors = other.armors;
            timestamp = other.timestamp;
            delta_yaw = other.delta_yaw;
            delta_pitch = other.delta_pitch;
        }
        return *this;
    }
};
}  // namespace auto_aim

#endif  // AUTO_AIM__DETECTION_RESULT_HPP
