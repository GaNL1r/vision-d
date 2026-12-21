#ifndef OMNIPERCEPTION__DETECTION_HPP
#define OMNIPERCEPTION__DETECTION_HPP

#include "tasks/auto_aim/detection_result.hpp"

namespace omniperception
{
// 保留旧命名空间接口，现有 Perceptron、Decider 和调用方无需迁移。
using DetectionResult = auto_aim::DetectionResult;
}  // namespace omniperception

#endif
