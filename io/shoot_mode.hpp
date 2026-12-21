#ifndef IO__SHOOT_MODE_HPP
#define IO__SHOOT_MODE_HPP

namespace io
{
// 发射通道选择是纯数据；瞄准算法无需为使用该枚举而包含 CAN 设备对象。
enum ShootMode
{
    left_shoot,
    right_shoot,
    both_shoot
};
}  // namespace io

#endif  // IO__SHOOT_MODE_HPP
