#include <cmath>
#include <iostream>
#include <stdexcept>

#include <opencv2/opencv.hpp>

#include "tasks/auto_aim/detector.hpp"

namespace
{
void require(bool condition, const char * message)
{
  if (!condition) throw std::runtime_error(message);
}

void draw_bar(
  cv::Mat & img, cv::Point2f center, double length_px, double width_px, double tilt_deg,
  cv::Scalar bgr)
{
  // 4x 超采样绘制精确连续物理尺寸灯条，避免 fillConvexPoly 端点像素包含造成的 +1 px 展宽。
  const double rad = tilt_deg * CV_PI / 180.0;
  const double ax = std::sin(rad);
  const double ay = std::cos(rad);
  const double nx = ay;
  const double ny = -ax;
  const double hl = 0.5 * length_px;
  const double hw = 0.5 * width_px;
  const int r = static_cast<int>(std::ceil(hl + hw)) + 2;
  const int x0 = std::max(0, static_cast<int>(std::floor(center.x)) - r);
  const int x1 = std::min(img.cols - 1, static_cast<int>(std::ceil(center.x)) + r);
  const int y0 = std::max(0, static_cast<int>(std::floor(center.y)) - r);
  const int y1 = std::min(img.rows - 1, static_cast<int>(std::ceil(center.y)) + r);
  for (int y = y0; y <= y1; ++y) {
    auto * row = img.ptr<cv::Vec3b>(y);
    for (int x = x0; x <= x1; ++x) {
      int inside = 0;
      for (int sy = 0; sy < 4; ++sy) {
        for (int sx = 0; sx < 4; ++sx) {
          const double px = (x - 0.375 + 0.25 * sx) - center.x;
          const double py = (y - 0.375 + 0.25 * sy) - center.y;
          const double s = px * ax + py * ay;
          const double p = px * nx + py * ny;
          if (std::abs(s) <= hl && std::abs(p) <= hw) ++inside;
        }
      }
      if (inside > 0) {
        const double cov = static_cast<double>(inside) / 16.0;
        for (int c = 0; c < 3; ++c) {
          const double val = row[x][c] * (1.0 - cov) + bgr[c] * cov;
          row[x][c] = static_cast<uchar>(std::clamp(std::lround(val), 0L, 255L));
        }
      }
    }
  }
}
}  // namespace

int main()
{
  auto_aim::Detector detector("configs/standard_srm.yaml", false);

  cv::Mat img(480, 640, CV_8UC3, cv::Scalar(10, 10, 10));
  // 1. 纯蓝灯条（非过曝，BGR2GRAY 仅约 48 < 110，旧版会彻底漏检！）
  draw_bar(img, {160.0F, 240.0F}, 30.0, 5.0, 6.0, cv::Scalar(220, 30, 20));
  // 2. 纯红灯条（非过曝，BGR2GRAY 仅约 86 < 110，旧版同样漏检！）
  draw_bar(img, {320.0F, 240.0F}, 32.0, 5.0, -5.0, cv::Scalar(20, 30, 220));
  // 3. 纯白反光条（应被色纯度门限过滤掉）
  draw_bar(img, {480.0F, 240.0F}, 30.0, 5.0, 0.0, cv::Scalar(240, 240, 240));

  // 模拟真实相机轻度离焦模糊
  cv::GaussianBlur(img, img, cv::Size(5, 5), 1.0);

  const auto lightbars = detector.detect_lightbars(img);
  require(lightbars.size() == 2,
    "must detect both non-overexposed blue/red lightbars and reject white glare");

  auto it = lightbars.begin();
  const auto & blue_lb = *it++;
  const auto & red_lb = *it++;

  const double blue_tilt_deg = std::atan2(blue_lb.top2bottom.x, blue_lb.top2bottom.y) * 180.0 / CV_PI;
  const double red_tilt_deg = std::atan2(red_lb.top2bottom.x, red_lb.top2bottom.y) * 180.0 / CV_PI;
  std::cout << "[detector_lightbar_test] blue: center=(" << blue_lb.center.x << "," << blue_lb.center.y
            << ") len=" << blue_lb.length << " tilt=" << blue_tilt_deg
            << " | red: center=(" << red_lb.center.x << "," << red_lb.center.y
            << ") len=" << red_lb.length << " tilt=" << red_tilt_deg << "\n";

  require(blue_lb.color == auto_aim::Color::blue, "left bar must be classified as blue");
  require(red_lb.color == auto_aim::Color::red, "middle bar must be classified as red");

  require(std::abs(blue_lb.center.x - 160.0F) < 0.8F && std::abs(blue_lb.center.y - 240.0F) < 0.8F,
    "blue lightbar sub-pixel center must match ground truth within 0.8 px");
  require(std::abs(blue_lb.length - 30.0) < 1.2,
    "blue lightbar FWHM length must match true 30 px without -3.4 px shortening");

  require(std::abs(red_lb.center.x - 320.0F) < 0.8F && std::abs(red_lb.center.y - 240.0F) < 0.8F,
    "red lightbar sub-pixel center must match ground truth within 0.8 px");
  require(std::abs(red_lb.length - 32.0) < 1.2,
    "red lightbar FWHM length must match true 32 px without -3.4 px shortening");

  require(std::abs(blue_tilt_deg - 6.0) < 1.5,
    "blue lightbar PCA axis tilt must match +6 deg within 1.5 deg");
  require(std::abs(red_tilt_deg - (-5.0)) < 1.5,
    "red lightbar PCA axis tilt must match -5 deg within 1.5 deg");

  // 4. 验证高分辨率 1440x1080 2x 步长粗检 + 原图亚像素精修同样精确。
  cv::Mat hires(1080, 1440, CV_8UC3, cv::Scalar(10, 10, 10));
  draw_bar(hires, {520.3F, 540.7F}, 34.0, 5.5, 4.0, cv::Scalar(225, 25, 15));
  draw_bar(hires, {900.6F, 540.2F}, 28.0, 5.0, -7.0, cv::Scalar(15, 25, 225));
  draw_bar(hires, {1100.0F, 540.0F}, 30.0, 5.0, 0.0, cv::Scalar(245, 245, 245));
  cv::GaussianBlur(hires, hires, cv::Size(5, 5), 1.0);
  const auto hires_lbs = detector.detect_lightbars(hires);
  require(hires_lbs.size() == 2,
    "1440x1080 strided coarse + full-res subpixel must detect 2 bars and reject glare");
  auto hit = hires_lbs.begin();
  const auto & hb = *hit++;
  const auto & hr = *hit++;
  require(std::abs(hb.center.x - 520.3F) < 0.5F && std::abs(hb.center.y - 540.7F) < 0.5F &&
          std::abs(hb.length - 34.0) < 0.8,
    "1440x1080 blue lightbar must retain full-resolution sub-pixel accuracy");
  require(std::abs(hr.center.x - 900.6F) < 0.5F && std::abs(hr.center.y - 540.2F) < 0.5F &&
          std::abs(hr.length - 28.0) < 0.8,
    "1440x1080 red lightbar must retain full-resolution sub-pixel accuracy");

  return 0;
}
