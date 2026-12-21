#include "detector.hpp"

#include <fmt/chrono.h>
#include <yaml-cpp/yaml.h>

#include <filesystem>
#include <utility>

#include "tools/img_tools.hpp"
#include "tools/logger.hpp"

namespace auto_aim
{
Detector::Detector(const std::string & config_path, bool debug)
: classifier_(config_path), debug_(debug)
{
  auto yaml = YAML::LoadFile(config_path);

  threshold_ = yaml["threshold"].as<double>();
  max_angle_error_ = yaml["max_angle_error"].as<double>() / 57.3;  // degree to rad
  min_lightbar_ratio_ = yaml["min_lightbar_ratio"].as<double>();
  max_lightbar_ratio_ = yaml["max_lightbar_ratio"].as<double>();
  min_lightbar_length_ = yaml["min_lightbar_length"].as<double>();
  min_armor_ratio_ = yaml["min_armor_ratio"].as<double>();
  max_armor_ratio_ = yaml["max_armor_ratio"].as<double>();
  max_side_ratio_ = yaml["max_side_ratio"].as<double>();
  min_confidence_ = yaml["min_confidence"].as<double>();
  max_rectangular_error_ = yaml["max_rectangular_error"].as<double>() / 57.3;  // degree to rad
  min_lightbar_color_diff_ = yaml["min_lightbar_color_diff"].IsDefined()
    ? std::max(0.0, yaml["min_lightbar_color_diff"].as<double>()) : 18.0;
  single_lightbar_detection_enabled_ = yaml["single_lightbar_update_enabled"].IsDefined()
    ? yaml["single_lightbar_update_enabled"].as<bool>() : true;

  save_path_ = "patterns";
  std::filesystem::create_directory(save_path_);
}

std::list<Lightbar> Detector::detect_lightbars(const cv::Mat & bgr_img) const
{
  std::list<Lightbar> lightbars;
  if (!single_lightbar_detection_enabled_ || bgr_img.empty()) return lightbars;

  // 高分辨率图像（如 1440x1080）在 2x 步长网格上做 max(B, R) 粗检（像素量降为 1/4），
  // 再回到原始分辨率 ROI 内做亮度加权 PCA + FWHM 亚像素精修，兼顾 <0.5 ms 耗时与 0.02 px 精度。
  const int stride = (bgr_img.type() == CV_8UC3 && bgr_img.cols >= 960 && bgr_img.rows >= 720) ? 2 : 1;
  const int ds_cols = (bgr_img.cols + stride - 1) / stride;
  const int ds_rows = (bgr_img.rows + stride - 1) / stride;
  cv::Mat binary_img(ds_rows, ds_cols, CV_8UC1);
  if (bgr_img.type() == CV_8UC3) {
    // 用红蓝通道最大值 max(B, R) 替代 BGR2GRAY（灰度会丢掉 89% 蓝通道与 70% 红通道），
    // 防止红蓝灯条在斜视角或非过曝时两头被截短或间歇性漏检。
    const int thresh = static_cast<int>(std::lround(threshold_));
    for (int dy = 0; dy < ds_rows; ++dy) {
      const auto * src = bgr_img.ptr<cv::Vec3b>(dy * stride);
      auto * dst = binary_img.ptr<uchar>(dy);
      for (int dx = 0; dx < ds_cols; ++dx) {
        const auto & px = src[dx * stride];
        dst[dx] = (std::max(px[0], px[2]) > thresh) ? 255 : 0;
      }
    }
  } else {
    cv::Mat gray_img;
    if (bgr_img.channels() == 1) {
      gray_img = bgr_img;
    } else {
      cv::cvtColor(bgr_img, gray_img, cv::COLOR_BGR2GRAY);
    }
    cv::threshold(gray_img, binary_img, threshold_, 255, cv::THRESH_BINARY);
  }

  std::vector<std::vector<cv::Point>> contours;
  cv::findContours(binary_img, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_NONE);
  std::size_t lightbar_id = 0;
  const std::size_t min_contour_pts = stride > 1 ? 4U : 5U;
  for (const auto & contour : contours) {
    if (contour.size() < min_contour_pts) continue;
    auto rect = cv::minAreaRect(contour);
    if (stride > 1) {
      rect.center.x *= static_cast<float>(stride);
      rect.center.y *= static_cast<float>(stride);
      rect.size.width *= static_cast<float>(stride);
      rect.size.height *= static_cast<float>(stride);
    }
    auto lightbar = Lightbar(rect, lightbar_id);
    if (lightbar.angle_error >= max_angle_error_) continue;
    if (lightbar.length <= 0.7 * min_lightbar_length_) continue;
    if (lightbar.ratio <= 0.8 * min_lightbar_ratio_ || lightbar.ratio >= 1.25 * max_lightbar_ratio_) {
      continue;
    }

    if (bgr_img.type() == CV_8UC3) {
      long long red_sum = 0;
      long long blue_sum = 0;
      int valid_pts = 0;
      for (const auto & pt : contour) {
        const int fx = std::min(bgr_img.cols - 1, pt.x * stride);
        const int fy = std::min(bgr_img.rows - 1, pt.y * stride);
        const auto & px = bgr_img.at<cv::Vec3b>(fy, fx);
        blue_sum += px[0];
        red_sum += px[2];
        ++valid_pts;
      }
      if (valid_pts == 0) continue;
      const double avg_diff =
        std::abs(static_cast<double>(blue_sum - red_sum)) / static_cast<double>(valid_pts);
      if (avg_diff < min_lightbar_color_diff_) continue;
      lightbar.color = blue_sum > red_sum ? Color::blue : Color::red;
      refine_lightbar_subpixel(lightbar, bgr_img);
      if (!check_geometry(lightbar)) continue;
    } else {
      if (!check_geometry(lightbar)) continue;
      lightbar.color = Color::blue;
    }
    lightbars.emplace_back(std::move(lightbar));
    ++lightbar_id;
  }

  lightbars.sort([](const Lightbar & a, const Lightbar & b) {
    return a.center.x < b.center.x;
  });
  return lightbars;
}

void Detector::refine_lightbar_subpixel(Lightbar & lightbar, const cv::Mat & bgr_img) const
{
  if (bgr_img.type() != CV_8UC3 || lightbar.length < 4.0) return;

  const int ch = (lightbar.color == Color::blue) ? 0 : 2;
  const double old_len = lightbar.length;
  const double hl0 = 0.5 * old_len;
  const double hw0 = std::max(1.5, 0.5 * lightbar.width);
  const int margin = std::max(3, static_cast<int>(std::ceil(0.30 * old_len)));

  cv::Rect roi_box = lightbar.rotated_rect.boundingRect();
  roi_box.x -= margin;
  roi_box.y -= margin;
  roi_box.width += 2 * margin;
  roi_box.height += 2 * margin;
  roi_box &= cv::Rect(0, 0, bgr_img.cols, bgr_img.rows);
  if (roi_box.width < 3 || roi_box.height < 3) return;

  double ux0 = lightbar.top2bottom.x / old_len;
  double uy0 = lightbar.top2bottom.y / old_len;
  if (uy0 < 0.0) {
    ux0 = -ux0;
    uy0 = -uy0;
  }
  const double nx0 = -uy0;
  const double ny0 = ux0;
  const double cx0 = lightbar.center.x;
  const double cy0 = lightbar.center.y;

  // 第一遍：统计灯条核心峰值与邻近背景亮度，计算自适应权重底噪。
  double peak_val = 0.0;
  double bg_sum = 0.0;
  int bg_cnt = 0;
  const double perp_core = hw0 + 1.0;
  const double perp_bg_lo = hw0 + 2.0;
  const double perp_bg_hi = hw0 + 4.5;
  for (int y = roi_box.y; y < roi_box.y + roi_box.height; ++y) {
    const auto * row = bgr_img.ptr<cv::Vec3b>(y);
    for (int x = roi_box.x; x < roi_box.x + roi_box.width; ++x) {
      const double dx = x - cx0;
      const double dy = y - cy0;
      const double s = dx * ux0 + dy * uy0;
      const double p = std::abs(dx * nx0 + dy * ny0);
      if (std::abs(s) <= hl0 + 1.0) {
        const double val = static_cast<double>(row[x][ch]);
        if (p <= perp_core) {
          if (val > peak_val) peak_val = val;
        } else if (p >= perp_bg_lo && p <= perp_bg_hi) {
          bg_sum += val;
          ++bg_cnt;
        }
      }
    }
  }
  if (peak_val < 20.0) return;
  const double bg_val = bg_cnt > 0
    ? std::min(bg_sum / static_cast<double>(bg_cnt), 0.35 * peak_val)
    : 0.0;
  const double w_floor = bg_val + 0.35 * (peak_val - bg_val);

  // 第二遍：亮度加权二阶矩求亚像素质心与加权 PCA 主轴方向。
  double sum_w = 0.0;
  double sum_wx = 0.0;
  double sum_wy = 0.0;
  double sum_wxx = 0.0;
  double sum_wxy = 0.0;
  double sum_wyy = 0.0;
  const double strip_s = hl0 + 3.0;
  const double strip_p = std::max(2.5, 1.5 * hw0);
  for (int y = roi_box.y; y < roi_box.y + roi_box.height; ++y) {
    const auto * row = bgr_img.ptr<cv::Vec3b>(y);
    for (int x = roi_box.x; x < roi_box.x + roi_box.width; ++x) {
      const double dx = x - cx0;
      const double dy = y - cy0;
      const double s = dx * ux0 + dy * uy0;
      const double p = std::abs(dx * nx0 + dy * ny0);
      if (std::abs(s) > strip_s || p > strip_p) continue;
      const double w = static_cast<double>(row[x][ch]) - w_floor;
      if (w <= 0.0) continue;
      sum_w += w;
      sum_wx += w * x;
      sum_wy += w * y;
      sum_wxx += w * x * x;
      sum_wxy += w * x * y;
      sum_wyy += w * y * y;
    }
  }
  if (sum_w < 1e-3) return;

  const double cx = sum_wx / sum_w;
  const double cy = sum_wy / sum_w;
  const double cxx = sum_wxx / sum_w - cx * cx;
  const double cxy = sum_wxy / sum_w - cx * cy;
  const double cyy = sum_wyy / sum_w - cy * cy;
  const double theta = 0.5 * std::atan2(2.0 * cxy, cxx - cyy);
  double ax = std::cos(theta);
  double ay = std::sin(theta);
  if (ay < 0.0) {
    ax = -ax;
    ay = -ay;
  }
  // 防 PCA 在短宽比极小的灯条上主轴翻转 90°。
  if (std::abs(ax * ux0 + ay * uy0) < 0.85) {
    ax = ux0;
    ay = uy0;
  }
  const double nax = -ay;
  const double nay = ax;

  // 第三步：沿主轴以 0.5 px 步长双线性采样主色通道，寻找 50% 半峰（FWHM）亚像素端点。
  const auto sample_bilinear = [&](double px, double py, double & out_val) -> bool {
    if (px < 0.0 || py < 0.0 || px >= bgr_img.cols - 1 || py >= bgr_img.rows - 1) {
      return false;
    }
    const int x0 = static_cast<int>(std::floor(px));
    const int y0 = static_cast<int>(std::floor(py));
    const double fx = px - x0;
    const double fy = py - y0;
    const auto * r0 = bgr_img.ptr<cv::Vec3b>(y0);
    const auto * r1 = bgr_img.ptr<cv::Vec3b>(y0 + 1);
    const double v00 = r0[x0][ch];
    const double v10 = r0[x0 + 1][ch];
    const double v01 = r1[x0][ch];
    const double v11 = r1[x0 + 1][ch];
    out_val = (1.0 - fy) * ((1.0 - fx) * v00 + fx * v10) +
              fy * ((1.0 - fx) * v01 + fx * v11);
    return true;
  };

  const double transverse_step = std::min(1.0, 0.4 * hw0);
  const auto sample_axial = [&](double s, double & out_val) -> bool {
    double acc = 0.0;
    int cnt = 0;
    for (int k = -1; k <= 1; ++k) {
      const double off = k * transverse_step;
      double v = 0.0;
      if (sample_bilinear(cx + s * ax + off * nax, cy + s * ay + off * nay, v)) {
        acc += v;
        ++cnt;
      }
    }
    if (cnt == 0) return false;
    out_val = acc / static_cast<double>(cnt);
    return true;
  };

  constexpr double kStep = 0.5;
  const double max_s = hl0 + static_cast<double>(margin);
  double axial_peak = 0.0;
  for (double s = -0.6 * hl0; s <= 0.6 * hl0 + 1e-6; s += kStep) {
    double v = 0.0;
    if (sample_axial(s, v) && v > axial_peak) axial_peak = v;
  }
  if (axial_peak < 20.0) return;
  const double half_level = bg_val + 0.50 * (axial_peak - bg_val);

  const auto find_half_crossing = [&](double dir, double & s_out) -> bool {
    double prev_s = 0.0;
    double prev_v = axial_peak;
    sample_axial(0.0, prev_v);
    for (double dist = kStep; dist <= max_s + 1e-6; dist += kStep) {
      const double cur_s = dir * dist;
      double cur_v = 0.0;
      if (!sample_axial(cur_s, cur_v)) return false;
      if (cur_v <= half_level && prev_v > half_level) {
        const double denom = std::max(1e-6, prev_v - cur_v);
        const double frac = (prev_v - half_level) / denom;
        s_out = prev_s + frac * (cur_s - prev_s);
        return true;
      }
      prev_s = cur_s;
      prev_v = cur_v;
    }
    return false;
  };

  double s_top = 0.0;
  double s_bot = 0.0;
  if (!find_half_crossing(-1.0, s_top) || !find_half_crossing(+1.0, s_bot)) return;

  const double refined_len = s_bot - s_top;
  if (!std::isfinite(refined_len) || refined_len < 0.65 * old_len || refined_len > 1.65 * old_len) {
    return;
  }

  const cv::Point2f new_top(
    static_cast<float>(cx + s_top * ax), static_cast<float>(cy + s_top * ay));
  const cv::Point2f new_bot(
    static_cast<float>(cx + s_bot * ax), static_cast<float>(cy + s_bot * ay));
  const cv::Point2f new_t2b = new_bot - new_top;
  const double new_angle = std::atan2(new_t2b.y, new_t2b.x);
  const double new_angle_err = std::abs(new_angle - CV_PI / 2);
  if (new_angle_err >= max_angle_error_) return;

  lightbar.top = new_top;
  lightbar.bottom = new_bot;
  lightbar.center = 0.5F * (new_top + new_bot);
  lightbar.top2bottom = new_t2b;
  lightbar.points.clear();
  lightbar.points.emplace_back(new_top);
  lightbar.points.emplace_back(new_bot);
  lightbar.angle = new_angle;
  lightbar.angle_error = new_angle_err;
  lightbar.length = refined_len;
  lightbar.ratio = refined_len / std::max(1.0, lightbar.width);
}

std::list<Armor> Detector::detect(const cv::Mat & bgr_img, int frame_count)
{
  // 彩色图转灰度图
  cv::Mat gray_img;
  cv::cvtColor(bgr_img, gray_img, cv::COLOR_BGR2GRAY);

  // 进行二值化
  cv::Mat binary_img;
  cv::threshold(gray_img, binary_img, threshold_, 255, cv::THRESH_BINARY);
  cv::imshow("binary_img", binary_img);

  // 获取轮廓点
  std::vector<std::vector<cv::Point>> contours;
  cv::findContours(binary_img, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_NONE);

  // 获取灯条
  std::size_t lightbar_id = 0;
  std::list<Lightbar> lightbars;
  for (const auto & contour : contours) {
    auto rotated_rect = cv::minAreaRect(contour);
    auto lightbar = Lightbar(rotated_rect, lightbar_id);

    if (!check_geometry(lightbar)) continue;

    lightbar.color = get_color(bgr_img, contour);
    lightbars.emplace_back(lightbar);
    lightbar_id += 1;
  }

  // 将灯条从左到右排序
  lightbars.sort([](const Lightbar & a, const Lightbar & b) { return a.center.x < b.center.x; });

  // 获取装甲板
  std::list<Armor> armors;
  for (auto left = lightbars.begin(); left != lightbars.end(); left++) {
    for (auto right = std::next(left); right != lightbars.end(); right++) {
      if (left->color != right->color) continue;

      auto armor = Armor(*left, *right);
      if (!check_geometry(armor)) continue;

      armor.pattern = get_pattern(bgr_img, armor);
      classifier_.classify(armor);
      if (!check_name(armor)) continue;

      armor.type = get_type(armor);
      if (!check_type(armor)) continue;

      armor.center_norm = get_center_norm(bgr_img, armor.center);
      armors.emplace_back(armor);
    }
  }

  // 检查装甲板是否存在共用灯条的情况
  for (auto armor1 = armors.begin(); armor1 != armors.end(); armor1++) {
    for (auto armor2 = std::next(armor1); armor2 != armors.end(); armor2++) {
      if (
        armor1->left.id != armor2->left.id && armor1->left.id != armor2->right.id &&
        armor1->right.id != armor2->left.id && armor1->right.id != armor2->right.id) {
        continue;
      }

      // 装甲板重叠, 保留roi小的
      if (armor1->left.id == armor2->left.id || armor1->right.id == armor2->right.id) {
        auto area1 = armor1->pattern.cols * armor1->pattern.rows;
        auto area2 = armor2->pattern.cols * armor2->pattern.rows;
        if (area1 < area2)
          armor2->duplicated = true;
        else
          armor1->duplicated = true;
      }

      // 装甲板相连，保留置信度大的
      if (armor1->left.id == armor2->right.id || armor1->right.id == armor2->left.id) {
        if (armor1->confidence < armor2->confidence)
          armor1->duplicated = true;
        else
          armor2->duplicated = true;
      }
    }
  }

  armors.remove_if([&](const Armor & a) { return a.duplicated; });

  if (debug_) show_result(binary_img, bgr_img, lightbars, armors, frame_count);

  return armors;
}

bool Detector::detect(Armor & armor, const cv::Mat & bgr_img)
{
  // 取得四个角点
  auto tl = armor.points[0];
  auto tr = armor.points[1];
  auto br = armor.points[2];
  auto bl = armor.points[3];
  // 计算向量和调整后的点
  auto lt2b = bl - tl;
  auto rt2b = br - tr;
  auto tl1 = (tl + bl) / 2 - lt2b;
  auto bl1 = (tl + bl) / 2 + lt2b;
  auto br1 = (tr + br) / 2 + rt2b;
  auto tr1 = (tr + br) / 2 - rt2b;
  auto tl2tr = tr1 - tl1;
  auto bl2br = br1 - bl1;
  auto tl2 = (tl1 + tr) / 2 - 0.75 * tl2tr;
  auto tr2 = (tl1 + tr) / 2 + 0.75 * tl2tr;
  auto bl2 = (bl1 + br) / 2 - 0.75 * bl2br;
  auto br2 = (bl1 + br) / 2 + 0.75 * bl2br;
  // 构造新的四个角点
  std::vector<cv::Point> points = {tl2, tr2, br2, bl2};
  auto armor_rotaterect = cv::minAreaRect(points);
  cv::Rect boundingBox = armor_rotaterect.boundingRect();
  // 检查boundingBox是否超出图像边界
  if (
    boundingBox.x < 0 || boundingBox.y < 0 || boundingBox.x + boundingBox.width > bgr_img.cols ||
    boundingBox.y + boundingBox.height > bgr_img.rows) {
    return false;
  }

  // 在图像上裁剪出这个矩形区域（ROI）
  cv::Mat armor_roi = bgr_img(boundingBox);
  if (armor_roi.empty()) {
    return false;
  }

  // 彩色图转灰度图
  cv::Mat gray_img;
  cv::cvtColor(armor_roi, gray_img, cv::COLOR_BGR2GRAY);
  // 进行二值化
  cv::Mat binary_img;
  cv::threshold(gray_img, binary_img, threshold_, 255, cv::THRESH_BINARY);
  // cv::imshow("binary_img", binary_img);
  // 获取轮廓点
  std::vector<std::vector<cv::Point>> contours;
  cv::findContours(binary_img, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_NONE);
  // 获取灯条
  std::size_t lightbar_id = 0;
  std::list<Lightbar> lightbars;
  for (const auto & contour : contours) {
    auto rotated_rect = cv::minAreaRect(contour);
    auto lightbar = Lightbar(rotated_rect, lightbar_id);

    if (!check_geometry(lightbar)) continue;

    lightbar.color = get_color(bgr_img, contour);
    // lightbar_points_corrector(lightbar, gray_img); //关闭PCA
    lightbars.emplace_back(lightbar);
    lightbar_id += 1;
  }

  if (lightbars.size() < 2) return false;

  // 将灯条从左到右排序
  lightbars.sort([](const Lightbar & a, const Lightbar & b) { return a.center.x < b.center.x; });

  // 计算与 tl_roi, bl_roi 和 br_roi, tr_roi 距离最近的灯条
  Lightbar * closest_left_lightbar = nullptr;
  Lightbar * closest_right_lightbar = nullptr;
  float min_distance_tl_bl = std::numeric_limits<float>::max();
  float min_distance_br_tr = std::numeric_limits<float>::max();
  for (auto & lightbar : lightbars) {
    float distance_tl_bl =
      cv::norm(tl - (lightbar.top + cv::Point2f(boundingBox.x, boundingBox.y))) +
      cv::norm(bl - (lightbar.bottom + cv::Point2f(boundingBox.x, boundingBox.y)));
    if (distance_tl_bl < min_distance_tl_bl) {
      min_distance_tl_bl = distance_tl_bl;
      closest_left_lightbar = &lightbar;
    }
    float distance_br_tr =
      cv::norm(br - (lightbar.bottom + cv::Point2f(boundingBox.x, boundingBox.y))) +
      cv::norm(tr - (lightbar.top + cv::Point2f(boundingBox.x, boundingBox.y)));
    if (distance_br_tr < min_distance_br_tr) {
      min_distance_br_tr = distance_br_tr;
      closest_right_lightbar = &lightbar;
    }
  }

  // tools::logger()->debug(
  // "min_distance_br_tr + min_distance_tl_bl is {}", min_distance_br_tr + min_distance_tl_bl);
  // std::vector<cv::Point2f> points2f{
  //   closest_left_lightbar->top, closest_left_lightbar->bottom, closest_right_lightbar->bottom,
  //   closest_right_lightbar->top};
  // tools::draw_points(armor_roi, points2f, {0, 0, 255}, 2);
  // cv::imshow("armor_roi", armor_roi);

  if (
    closest_left_lightbar && closest_right_lightbar &&
    min_distance_br_tr + min_distance_tl_bl < 15) {
    // 将四个点从armor_roi坐标系转换到原始图像坐标系
    armor.points[0] = closest_left_lightbar->top + cv::Point2f(boundingBox.x, boundingBox.y);
    armor.points[1] = closest_right_lightbar->top + cv::Point2f(boundingBox.x, boundingBox.y);
    armor.points[2] = closest_right_lightbar->bottom + cv::Point2f(boundingBox.x, boundingBox.y);
    armor.points[3] = closest_left_lightbar->bottom + cv::Point2f(boundingBox.x, boundingBox.y);
    return true;
  }

  return false;
}

bool Detector::check_geometry(const Lightbar & lightbar) const
{
  auto angle_ok = lightbar.angle_error < max_angle_error_;
  auto ratio_ok = lightbar.ratio > min_lightbar_ratio_ && lightbar.ratio < max_lightbar_ratio_;
  auto length_ok = lightbar.length > min_lightbar_length_;
  return angle_ok && ratio_ok && length_ok;
}

bool Detector::check_geometry(const Armor & armor) const
{
  auto ratio_ok = armor.ratio > min_armor_ratio_ && armor.ratio < max_armor_ratio_;
  auto side_ratio_ok = armor.side_ratio < max_side_ratio_;
  auto rectangular_error_ok = armor.rectangular_error < max_rectangular_error_;
  return ratio_ok && side_ratio_ok && rectangular_error_ok;
}

bool Detector::check_name(const Armor & armor) const
{
  auto name_ok = armor.name != ArmorName::not_armor;
  auto confidence_ok = armor.confidence > min_confidence_;

  // 保存不确定的图案，用于分类器的迭代
  if (name_ok && !confidence_ok) save(armor);

  // 出现 5号 则显示 debug 信息。但不过滤。
  if (armor.name == ArmorName::five) tools::logger()->debug("See pattern 5");

  return name_ok && confidence_ok;
}

bool Detector::check_type(const Armor & armor) const
{
  auto name_ok = armor.type == ArmorType::small
                   ? (armor.name != ArmorName::one && armor.name != ArmorName::base)
                   : (armor.name == ArmorName::one || armor.name == ArmorName::base);

  // 保存异常的图案，用于分类器的迭代
  if (!name_ok) {
    tools::logger()->debug(
      "see strange armor: {} {}", ARMOR_TYPES[armor.type], ARMOR_NAMES[armor.name]);
    save(armor);
  }

  return name_ok;
}

Color Detector::get_color(const cv::Mat & bgr_img, const std::vector<cv::Point> & contour) const
{
  int red_sum = 0, blue_sum = 0;

  for (const auto & point : contour) {
    red_sum += bgr_img.at<cv::Vec3b>(point)[2];
    blue_sum += bgr_img.at<cv::Vec3b>(point)[0];
  }

  return blue_sum > red_sum ? Color::blue : Color::red;
}

cv::Mat Detector::get_pattern(const cv::Mat & bgr_img, const Armor & armor) const
{
  // 延长灯条获得装甲板角点
  // 1.125 = 0.5 * armor_height / lightbar_length = 0.5 * 126mm / 56mm
  auto tl = armor.left.center - armor.left.top2bottom * 1.125;
  auto bl = armor.left.center + armor.left.top2bottom * 1.125;
  auto tr = armor.right.center - armor.right.top2bottom * 1.125;
  auto br = armor.right.center + armor.right.top2bottom * 1.125;

  auto roi_left = std::max<int>(std::min(tl.x, bl.x), 0);
  auto roi_top = std::max<int>(std::min(tl.y, tr.y), 0);
  auto roi_right = std::min<int>(std::max(tr.x, br.x), bgr_img.cols);
  auto roi_bottom = std::min<int>(std::max(bl.y, br.y), bgr_img.rows);
  auto roi_tl = cv::Point(roi_left, roi_top);
  auto roi_br = cv::Point(roi_right, roi_bottom);
  auto roi = cv::Rect(roi_tl, roi_br);

  return bgr_img(roi);
}

ArmorType Detector::get_type(const Armor & armor)
{
  /// 优先根据当前armor.ratio判断
  /// TODO: 25赛季是否还需要根据比例判断大小装甲？能否根据图案直接判断？

  if (armor.ratio > 3.0) {
    // tools::logger()->debug(
    //   "[Detector] get armor type by ratio: BIG {} {:.2f}", ARMOR_NAMES[armor.name], armor.ratio);
    return ArmorType::big;
  }

  if (armor.ratio < 2.5) {
    // tools::logger()->debug(
    //   "[Detector] get armor type by ratio: SMALL {} {:.2f}", ARMOR_NAMES[armor.name], armor.ratio);
    return ArmorType::small;
  }

  // tools::logger()->debug("[Detector] get armor type by name: {}", ARMOR_NAMES[armor.name]);

  // 英雄、基地只能是大装甲板
  if (armor.name == ArmorName::one || armor.name == ArmorName::base) {
    return ArmorType::big;
  }

  // 其他所有（工程、哨兵、前哨站、步兵）都是小装甲板
  /// TODO: 基地顶装甲是小装甲板
  return ArmorType::small;
}

cv::Point2f Detector::get_center_norm(const cv::Mat & bgr_img, const cv::Point2f & center) const
{
  auto h = bgr_img.rows;
  auto w = bgr_img.cols;
  return {center.x / w, center.y / h};
}

void Detector::save(const Armor & armor) const
{
  auto file_name = fmt::format("{:%Y-%m-%d_%H-%M-%S}", std::chrono::system_clock::now());
  auto img_path = fmt::format("{}/{}_{}.jpg", save_path_, armor.name, file_name);
  cv::imwrite(img_path, armor.pattern);
}

void Detector::show_result(
  const cv::Mat & binary_img, const cv::Mat & bgr_img, const std::list<Lightbar> & lightbars,
  const std::list<Armor> & armors, int frame_count) const
{
  auto detection = bgr_img.clone();
  tools::draw_text(detection, fmt::format("[{}]", frame_count), {10, 30}, {255, 255, 255});

  for (const auto & lightbar : lightbars) {
    auto info = fmt::format(
      "{:.1f} {:.1f} {:.1f} {}", lightbar.angle_error * 57.3, lightbar.ratio, lightbar.length,
      COLORS[lightbar.color]);
    tools::draw_text(detection, info, lightbar.top, {0, 255, 255});
    tools::draw_points(detection, lightbar.points, {0, 255, 255}, 3);
  }

  for (const auto & armor : armors) {
    auto info = fmt::format(
      "{:.2f} {:.2f} {:.1f} {:.2f} {} {}", armor.ratio, armor.side_ratio,
      armor.rectangular_error * 57.3, armor.confidence, ARMOR_NAMES[armor.name],
      ARMOR_TYPES[armor.type]);
    tools::draw_points(detection, armor.points, {0, 255, 0});
    tools::draw_text(detection, info, armor.left.bottom, {0, 255, 0});
  }

  cv::Mat binary_img2;
  cv::resize(binary_img, binary_img2, {}, 0.5, 0.5);  // 显示时缩小图片尺寸
  cv::resize(detection, detection, {}, 0.5, 0.5);     // 显示时缩小图片尺寸

  // cv::imshow("threshold", binary_img2);
  cv::imshow("detection", detection);
}

void Detector::lightbar_points_corrector(Lightbar & lightbar, const cv::Mat & gray_img) const
{
  // 配置参数
  constexpr float MAX_BRIGHTNESS = 25;  // 归一化最大亮度值
  constexpr float ROI_SCALE = 0.07;     // ROI扩展比例
  constexpr float SEARCH_START = 0.4;   // 搜索起始位置比例（原0.8/2）
  constexpr float SEARCH_END = 0.6;     // 搜索结束位置比例（原1.2/2）

  // 扩展并裁剪ROI
  cv::Rect roi_box = lightbar.rotated_rect.boundingRect();
  roi_box.x -= roi_box.width * ROI_SCALE;
  roi_box.y -= roi_box.height * ROI_SCALE;
  roi_box.width += 2 * roi_box.width * ROI_SCALE;
  roi_box.height += 2 * roi_box.height * ROI_SCALE;

  // 边界约束
  roi_box &= cv::Rect(0, 0, gray_img.cols, gray_img.rows);

  // 归一化ROI
  cv::Mat roi = gray_img(roi_box);
  const float mean_val = cv::mean(roi)[0];
  roi.convertTo(roi, CV_32F);
  cv::normalize(roi, roi, 0, MAX_BRIGHTNESS, cv::NORM_MINMAX);

  // 计算质心
  const cv::Moments moments = cv::moments(roi);
  const cv::Point2f centroid(
    moments.m10 / moments.m00 + roi_box.x, moments.m01 / moments.m00 + roi_box.y);

  // 生成稀疏点云（优化性能）
  std::vector<cv::Point2f> points;
  for (int i = 0; i < roi.rows; ++i) {
    for (int j = 0; j < roi.cols; ++j) {
      const float weight = roi.at<float>(i, j);
      if (weight > 1e-3) {          // 忽略极小值提升性能
        points.emplace_back(j, i);  // 坐标相对于ROI区域
      }
    }
  }

  // PCA计算对称轴方向
  cv::PCA pca(cv::Mat(points).reshape(1), cv::Mat(), cv::PCA::DATA_AS_ROW);
  cv::Point2f axis(pca.eigenvectors.at<float>(0, 0), pca.eigenvectors.at<float>(0, 1));
  axis /= cv::norm(axis);
  if (axis.y > 0) axis = -axis;  // 统一方向

  const auto find_corner = [&](int direction) -> cv::Point2f {
    const float dx = axis.x * direction;
    const float dy = axis.y * direction;
    const float search_length = lightbar.length * (SEARCH_END - SEARCH_START);

    std::vector<cv::Point2f> candidates;

    // 横向采样多个候选线
    const int half_width = (lightbar.width - 2) / 2;
    for (int i_offset = -half_width; i_offset <= half_width; ++i_offset) {
      // 计算搜索起点
      cv::Point2f start_point(
        centroid.x + lightbar.length * SEARCH_START * dx + i_offset,
        centroid.y + lightbar.length * SEARCH_START * dy);

      // 沿轴搜索亮度跳变点
      cv::Point2f corner = start_point;
      float max_diff = 0;
      bool found = false;

      for (float step = 0; step < search_length; ++step) {
        const cv::Point2f cur_point(start_point.x + dx * step, start_point.y + dy * step);

        // 边界检查
        if (
          cur_point.x < 0 || cur_point.x >= gray_img.cols || cur_point.y < 0 ||
          cur_point.y >= gray_img.rows) {
          break;
        }

        // 计算亮度差（使用双线性插值提升精度）
        const auto prev_val = gray_img.at<uchar>(cv::Point2i(cur_point - cv::Point2f(dx, dy)));
        const auto cur_val = gray_img.at<uchar>(cv::Point2i(cur_point));
        const float diff = prev_val - cur_val;

        if (diff > max_diff && prev_val > mean_val) {
          max_diff = diff;
          corner = cur_point - cv::Point2f(dx, dy);  // 跳变发生在上一位置
          found = true;
        }
      }

      if (found) {
        candidates.push_back(corner);
      }
    }

    // 返回候选点均值
    return candidates.empty()
             ? cv::Point2f(-1, -1)
             : std::accumulate(candidates.begin(), candidates.end(), cv::Point2f(0, 0)) /
                 static_cast<float>(candidates.size());
  };

  // 并行检测顶部和底部
  lightbar.top = find_corner(1);
  lightbar.bottom = find_corner(-1);
}

}  // namespace auto_aim
