// ********************************************************************************************************************
// Copyright [2026] Renesas Electronics Corporation and/or its licensors. All Rights Reserved.
//
// The contents of this file (the "contents") are proprietary and confidential to Renesas Electronics Corporation
// and/or its licensors ("Renesas") and subject to statutory and contractual protections.
//
// Unless otherwise expressly agreed in writing between Renesas and you: 1) you may not use, copy, modify, distribute,
// display, or perform the contents; 2) you may not use any name or mark of Renesas for advertising or publicity
// purposes or in connection with your use of the contents; 3) RENESAS MAKES NO WARRANTY OR REPRESENTATIONS ABOUT THE
// SUITABILITY OF THE CONTENTS FOR ANY PURPOSE; THE CONTENTS ARE PROVIDED "AS IS" WITHOUT ANY EXPRESS OR IMPLIED
// WARRANTY, INCLUDING THE IMPLIED WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE, AND
// NON-INFRINGEMENT; AND 4) RENESAS SHALL NOT BE LIABLE FOR ANY DIRECT, INDIRECT, SPECIAL, OR CONSEQUENTIAL DAMAGES,
// INCLUDING DAMAGES RESULTING FROM LOSS OF USE, DATA, OR PROJECTS, WHETHER IN ACTION OF CONTRACT OR TORT, ARISING OUT
// OF OR IN CONNECTION WITH THE USE OR PERFORMANCE OF THE CONTENTS. Third-party contents included in this file may be
// subject to different terms.
// ********************************************************************************************************************
#include <algorithm>
#include <array>
#include <builtin_interfaces/msg/time.hpp>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <exception>
#include <foxglove_msgs/msg/color.hpp>
#include <foxglove_msgs/msg/image_annotations.hpp>
#include <foxglove_msgs/msg/point2.hpp>
#include <foxglove_msgs/msg/points_annotation.hpp>
#include <foxglove_msgs/msg/text_annotation.hpp>
#include <memory>
#include <mutex>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <string>
#include <utility>
#include <vector>

#ifndef FOXGLOVE_KEYPOINT_PUBLISHER_BUILD_STANDALONE
#include <rclcpp_components/register_node_macro.hpp>
#endif

namespace foxglove_keypoint_publisher
{

namespace enc = sensor_msgs::image_encodings;

struct StoredAnnotations
{
  foxglove_msgs::msg::ImageAnnotations::ConstSharedPtr annotations;
  rclcpp::Time received_time;
};

enum class ImageFormat
{
  kRgb8,
  kBgr8,
  kRgba8,
  kBgra8,
  kMono8,
  kYuy2,
  kUyvy,
  kUnsupported
};

struct OverlayColor
{
  std::uint8_t r{0};
  std::uint8_t g{0};
  std::uint8_t b{0};
  std::uint8_t a{255};
  std::uint8_t y{16};
  std::uint8_t u{128};
  std::uint8_t v{128};
};

bool is_zero_time(const builtin_interfaces::msg::Time & stamp)
{
  return stamp.sec == 0 && stamp.nanosec == 0;
}

std::int64_t to_nsec(const builtin_interfaces::msg::Time & stamp)
{
  return static_cast<std::int64_t>(stamp.sec) * 1000000000LL +
         static_cast<std::int64_t>(stamp.nanosec);
}

std::uint8_t clamp_u8(double value)
{
  return static_cast<std::uint8_t>(std::clamp(std::lround(value), 0L, 255L));
}

std::uint8_t alpha_u8(double alpha) { return clamp_u8(std::clamp(alpha, 0.0, 1.0) * 255.0); }

std::uint8_t blend_u8(std::uint8_t dst, std::uint8_t src, std::uint8_t alpha)
{
  if (alpha == 0U) {
    return dst;
  }
  if (alpha == 255U) {
    return src;
  }
  return static_cast<std::uint8_t>(
    (static_cast<unsigned>(src) * alpha + static_cast<unsigned>(dst) * (255U - alpha) + 127U) /
    255U);
}

std::string normalized_encoding(const std::string & encoding)
{
  if (
    encoding == enc::RGB8 || encoding == enc::BGR8 || encoding == enc::RGBA8 ||
    encoding == enc::BGRA8 || encoding == enc::MONO8 || encoding == enc::YUV422 ||
    encoding == enc::YUV422_YUY2 || encoding == enc::YUYV || encoding == enc::UYVY) {
    return encoding;
  }
  if (encoding == "RGB8") {
    return enc::RGB8;
  }
  if (encoding == "BGR8") {
    return enc::BGR8;
  }
  if (encoding == "RGBA8") {
    return enc::RGBA8;
  }
  if (encoding == "BGRA8") {
    return enc::BGRA8;
  }
  if (encoding == "MONO8") {
    return enc::MONO8;
  }
  if (encoding == "yuyv" || encoding == "YUYV" || encoding == "YUY2") {
    return enc::YUV422_YUY2;
  }
  if (encoding == "uyvy" || encoding == "UYVY" || encoding == "yuv422") {
    return enc::YUV422;
  }
  return encoding;
}

ImageFormat image_format(const std::string & encoding)
{
  const auto normalized = normalized_encoding(encoding);
  if (normalized == enc::RGB8) {
    return ImageFormat::kRgb8;
  }
  if (normalized == enc::BGR8) {
    return ImageFormat::kBgr8;
  }
  if (normalized == enc::RGBA8) {
    return ImageFormat::kRgba8;
  }
  if (normalized == enc::BGRA8) {
    return ImageFormat::kBgra8;
  }
  if (normalized == enc::MONO8) {
    return ImageFormat::kMono8;
  }
  if (normalized == enc::YUV422_YUY2 || normalized == enc::YUYV) {
    return ImageFormat::kYuy2;
  }
  if (normalized == enc::YUV422 || normalized == enc::UYVY) {
    return ImageFormat::kUyvy;
  }
  return ImageFormat::kUnsupported;
}

std::size_t bytes_per_pixel(ImageFormat format)
{
  switch (format) {
    case ImageFormat::kRgb8:
    case ImageFormat::kBgr8:
      return 3;
    case ImageFormat::kRgba8:
    case ImageFormat::kBgra8:
      return 4;
    case ImageFormat::kMono8:
      return 1;
    case ImageFormat::kYuy2:
    case ImageFormat::kUyvy:
      return 2;
    case ImageFormat::kUnsupported:
      return 0;
  }
  return 0;
}

bool is_yuv422(ImageFormat format)
{
  return format == ImageFormat::kYuy2 || format == ImageFormat::kUyvy;
}

bool validate_image(const sensor_msgs::msg::Image & image, ImageFormat format, std::string & error)
{
  const std::size_t bpp = bytes_per_pixel(format);
  if (bpp == 0 || image.width == 0 || image.height == 0) {
    error = "unsupported or empty image encoding: " + image.encoding;
    return false;
  }
  if (is_yuv422(format) && (image.width % 2U) != 0U) {
    error = "YUV422 image width must be even";
    return false;
  }
  const std::size_t packed_step = static_cast<std::size_t>(image.width) * bpp;
  const std::size_t required_size = static_cast<std::size_t>(image.step) * image.height;
  if (image.step < packed_step || image.data.size() < required_size) {
    error = "invalid image step or truncated image data";
    return false;
  }
  return true;
}

OverlayColor to_overlay_color(const foxglove_msgs::msg::Color & color)
{
  OverlayColor output;
  output.r = clamp_u8(color.r * 255.0);
  output.g = clamp_u8(color.g * 255.0);
  output.b = clamp_u8(color.b * 255.0);
  output.a = alpha_u8(color.a);
  output.y = clamp_u8(0.299 * output.r + 0.587 * output.g + 0.114 * output.b);
  output.u = clamp_u8(-0.168736 * output.r - 0.331264 * output.g + 0.5 * output.b + 128.0);
  output.v = clamp_u8(0.5 * output.r - 0.418688 * output.g - 0.081312 * output.b + 128.0);
  return output;
}

OverlayColor with_coverage(OverlayColor color, double coverage)
{
  color.a = static_cast<std::uint8_t>(std::clamp(
    std::lround(static_cast<double>(color.a) * std::clamp(coverage, 0.0, 1.0)), 0L, 255L));
  return color;
}

foxglove_msgs::msg::Color point_color(
  const foxglove_msgs::msg::PointsAnnotation & points, std::size_t index, bool fill)
{
  if (index < points.outline_colors.size()) {
    return points.outline_colors[index];
  }
  return fill ? points.fill_color : points.outline_color;
}

foxglove_msgs::msg::Color segment_color(
  const foxglove_msgs::msg::PointsAnnotation & points, std::size_t segment_index)
{
  if (segment_index < points.outline_colors.size()) {
    return points.outline_colors[segment_index];
  }
  return points.outline_color;
}

bool has_visible_color(const foxglove_msgs::msg::Color & color) { return color.a > 0.0; }

bool has_visible_color(const std::vector<foxglove_msgs::msg::Color> & colors)
{
  return std::any_of(
    colors.begin(), colors.end(), [](const auto & color) { return has_visible_color(color); });
}

bool has_drawable_points(const foxglove_msgs::msg::PointsAnnotation & points)
{
  return !points.points.empty() && points.thickness > 0.0 &&
         (has_visible_color(points.fill_color) || has_visible_color(points.outline_color) ||
          has_visible_color(points.outline_colors));
}

bool has_drawable_points(const std::vector<foxglove_msgs::msg::ImageAnnotations> & annotations)
{
  for (const auto & group : annotations) {
    if (std::any_of(group.points.begin(), group.points.end(), [](const auto & points) {
          return has_drawable_points(points);
        })) {
      return true;
    }
  }
  return false;
}

bool has_drawable_texts(const std::vector<foxglove_msgs::msg::ImageAnnotations> & annotations)
{
  for (const auto & group : annotations) {
    if (std::any_of(group.texts.begin(), group.texts.end(), [](const auto & text) {
          return !text.text.empty() && text.font_size > 0.0 && has_visible_color(text.text_color);
        })) {
      return true;
    }
  }
  return false;
}

const std::array<std::uint8_t, 7> & glyph_rows(char c)
{
  static constexpr std::array<std::uint8_t, 7> blank = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
  static constexpr std::array<std::uint8_t, 7> question = {0x0E, 0x11, 0x01, 0x02,
                                                           0x04, 0x00, 0x04};

  switch (c) {
    case ' ':
      return blank;
    case '!': {
      static constexpr std::array<std::uint8_t, 7> glyph = {0x04, 0x04, 0x04, 0x04,
                                                            0x04, 0x00, 0x04};
      return glyph;
    }
    case '#': {
      static constexpr std::array<std::uint8_t, 7> glyph = {0x0A, 0x1F, 0x0A, 0x0A,
                                                            0x1F, 0x0A, 0x00};
      return glyph;
    }
    case '%': {
      static constexpr std::array<std::uint8_t, 7> glyph = {0x19, 0x19, 0x02, 0x04,
                                                            0x08, 0x13, 0x13};
      return glyph;
    }
    case '(': {
      static constexpr std::array<std::uint8_t, 7> glyph = {0x02, 0x04, 0x08, 0x08,
                                                            0x08, 0x04, 0x02};
      return glyph;
    }
    case ')': {
      static constexpr std::array<std::uint8_t, 7> glyph = {0x08, 0x04, 0x02, 0x02,
                                                            0x02, 0x04, 0x08};
      return glyph;
    }
    case '+': {
      static constexpr std::array<std::uint8_t, 7> glyph = {0x00, 0x04, 0x04, 0x1F,
                                                            0x04, 0x04, 0x00};
      return glyph;
    }
    case ',': {
      static constexpr std::array<std::uint8_t, 7> glyph = {0x00, 0x00, 0x00, 0x00,
                                                            0x00, 0x04, 0x08};
      return glyph;
    }
    case '-': {
      static constexpr std::array<std::uint8_t, 7> glyph = {0x00, 0x00, 0x00, 0x1F,
                                                            0x00, 0x00, 0x00};
      return glyph;
    }
    case '.': {
      static constexpr std::array<std::uint8_t, 7> glyph = {0x00, 0x00, 0x00, 0x00,
                                                            0x00, 0x0C, 0x0C};
      return glyph;
    }
    case '/': {
      static constexpr std::array<std::uint8_t, 7> glyph = {0x01, 0x01, 0x02, 0x04,
                                                            0x08, 0x10, 0x10};
      return glyph;
    }
    case '0': {
      static constexpr std::array<std::uint8_t, 7> glyph = {0x0E, 0x11, 0x13, 0x15,
                                                            0x19, 0x11, 0x0E};
      return glyph;
    }
    case '1': {
      static constexpr std::array<std::uint8_t, 7> glyph = {0x04, 0x0C, 0x04, 0x04,
                                                            0x04, 0x04, 0x0E};
      return glyph;
    }
    case '2': {
      static constexpr std::array<std::uint8_t, 7> glyph = {0x0E, 0x11, 0x01, 0x02,
                                                            0x04, 0x08, 0x1F};
      return glyph;
    }
    case '3': {
      static constexpr std::array<std::uint8_t, 7> glyph = {0x1E, 0x01, 0x01, 0x0E,
                                                            0x01, 0x01, 0x1E};
      return glyph;
    }
    case '4': {
      static constexpr std::array<std::uint8_t, 7> glyph = {0x02, 0x06, 0x0A, 0x12,
                                                            0x1F, 0x02, 0x02};
      return glyph;
    }
    case '5': {
      static constexpr std::array<std::uint8_t, 7> glyph = {0x1F, 0x10, 0x10, 0x1E,
                                                            0x01, 0x01, 0x1E};
      return glyph;
    }
    case '6': {
      static constexpr std::array<std::uint8_t, 7> glyph = {0x06, 0x08, 0x10, 0x1E,
                                                            0x11, 0x11, 0x0E};
      return glyph;
    }
    case '7': {
      static constexpr std::array<std::uint8_t, 7> glyph = {0x1F, 0x01, 0x02, 0x04,
                                                            0x08, 0x08, 0x08};
      return glyph;
    }
    case '8': {
      static constexpr std::array<std::uint8_t, 7> glyph = {0x0E, 0x11, 0x11, 0x0E,
                                                            0x11, 0x11, 0x0E};
      return glyph;
    }
    case '9': {
      static constexpr std::array<std::uint8_t, 7> glyph = {0x0E, 0x11, 0x11, 0x0F,
                                                            0x01, 0x02, 0x0C};
      return glyph;
    }
    case ':': {
      static constexpr std::array<std::uint8_t, 7> glyph = {0x00, 0x0C, 0x0C, 0x00,
                                                            0x0C, 0x0C, 0x00};
      return glyph;
    }
    case '?':
      return question;
    case 'A': {
      static constexpr std::array<std::uint8_t, 7> glyph = {0x0E, 0x11, 0x11, 0x1F,
                                                            0x11, 0x11, 0x11};
      return glyph;
    }
    case 'B': {
      static constexpr std::array<std::uint8_t, 7> glyph = {0x1E, 0x11, 0x11, 0x1E,
                                                            0x11, 0x11, 0x1E};
      return glyph;
    }
    case 'C': {
      static constexpr std::array<std::uint8_t, 7> glyph = {0x0E, 0x11, 0x10, 0x10,
                                                            0x10, 0x11, 0x0E};
      return glyph;
    }
    case 'D': {
      static constexpr std::array<std::uint8_t, 7> glyph = {0x1E, 0x11, 0x11, 0x11,
                                                            0x11, 0x11, 0x1E};
      return glyph;
    }
    case 'E': {
      static constexpr std::array<std::uint8_t, 7> glyph = {0x1F, 0x10, 0x10, 0x1E,
                                                            0x10, 0x10, 0x1F};
      return glyph;
    }
    case 'F': {
      static constexpr std::array<std::uint8_t, 7> glyph = {0x1F, 0x10, 0x10, 0x1E,
                                                            0x10, 0x10, 0x10};
      return glyph;
    }
    case 'G': {
      static constexpr std::array<std::uint8_t, 7> glyph = {0x0E, 0x11, 0x10, 0x17,
                                                            0x11, 0x11, 0x0E};
      return glyph;
    }
    case 'H': {
      static constexpr std::array<std::uint8_t, 7> glyph = {0x11, 0x11, 0x11, 0x1F,
                                                            0x11, 0x11, 0x11};
      return glyph;
    }
    case 'I': {
      static constexpr std::array<std::uint8_t, 7> glyph = {0x0E, 0x04, 0x04, 0x04,
                                                            0x04, 0x04, 0x0E};
      return glyph;
    }
    case 'J': {
      static constexpr std::array<std::uint8_t, 7> glyph = {0x07, 0x02, 0x02, 0x02,
                                                            0x12, 0x12, 0x0C};
      return glyph;
    }
    case 'K': {
      static constexpr std::array<std::uint8_t, 7> glyph = {0x11, 0x12, 0x14, 0x18,
                                                            0x14, 0x12, 0x11};
      return glyph;
    }
    case 'L': {
      static constexpr std::array<std::uint8_t, 7> glyph = {0x10, 0x10, 0x10, 0x10,
                                                            0x10, 0x10, 0x1F};
      return glyph;
    }
    case 'M': {
      static constexpr std::array<std::uint8_t, 7> glyph = {0x11, 0x1B, 0x15, 0x15,
                                                            0x11, 0x11, 0x11};
      return glyph;
    }
    case 'N': {
      static constexpr std::array<std::uint8_t, 7> glyph = {0x11, 0x19, 0x15, 0x13,
                                                            0x11, 0x11, 0x11};
      return glyph;
    }
    case 'O': {
      static constexpr std::array<std::uint8_t, 7> glyph = {0x0E, 0x11, 0x11, 0x11,
                                                            0x11, 0x11, 0x0E};
      return glyph;
    }
    case 'P': {
      static constexpr std::array<std::uint8_t, 7> glyph = {0x1E, 0x11, 0x11, 0x1E,
                                                            0x10, 0x10, 0x10};
      return glyph;
    }
    case 'Q': {
      static constexpr std::array<std::uint8_t, 7> glyph = {0x0E, 0x11, 0x11, 0x11,
                                                            0x15, 0x12, 0x0D};
      return glyph;
    }
    case 'R': {
      static constexpr std::array<std::uint8_t, 7> glyph = {0x1E, 0x11, 0x11, 0x1E,
                                                            0x14, 0x12, 0x11};
      return glyph;
    }
    case 'S': {
      static constexpr std::array<std::uint8_t, 7> glyph = {0x0F, 0x10, 0x10, 0x0E,
                                                            0x01, 0x01, 0x1E};
      return glyph;
    }
    case 'T': {
      static constexpr std::array<std::uint8_t, 7> glyph = {0x1F, 0x04, 0x04, 0x04,
                                                            0x04, 0x04, 0x04};
      return glyph;
    }
    case 'U': {
      static constexpr std::array<std::uint8_t, 7> glyph = {0x11, 0x11, 0x11, 0x11,
                                                            0x11, 0x11, 0x0E};
      return glyph;
    }
    case 'V': {
      static constexpr std::array<std::uint8_t, 7> glyph = {0x11, 0x11, 0x11, 0x11,
                                                            0x11, 0x0A, 0x04};
      return glyph;
    }
    case 'W': {
      static constexpr std::array<std::uint8_t, 7> glyph = {0x11, 0x11, 0x11, 0x15,
                                                            0x15, 0x15, 0x0A};
      return glyph;
    }
    case 'X': {
      static constexpr std::array<std::uint8_t, 7> glyph = {0x11, 0x11, 0x0A, 0x04,
                                                            0x0A, 0x11, 0x11};
      return glyph;
    }
    case 'Y': {
      static constexpr std::array<std::uint8_t, 7> glyph = {0x11, 0x11, 0x0A, 0x04,
                                                            0x04, 0x04, 0x04};
      return glyph;
    }
    case 'Z': {
      static constexpr std::array<std::uint8_t, 7> glyph = {0x1F, 0x01, 0x02, 0x04,
                                                            0x08, 0x10, 0x1F};
      return glyph;
    }
    default:
      return question;
  }
}

char normalize_text_char(char c)
{
  const unsigned char value = static_cast<unsigned char>(c);
  if (value < 0x20U || value > 0x7EU) {
    return '?';
  }
  if (c >= 'a' && c <= 'z') {
    return static_cast<char>(c - 'a' + 'A');
  }
  return c;
}

class RawImagePainter
{
public:
  RawImagePainter(
    sensor_msgs::msg::Image & image, ImageFormat format, bool anti_aliasing, bool render_text)
  : image_(image), format_(format), anti_aliasing_(anti_aliasing), render_text_(render_text)
  {
  }

  void draw(const std::vector<foxglove_msgs::msg::ImageAnnotations> & annotations)
  {
    for (const auto & group : annotations) {
      for (const auto & points : group.points) {
        if (points.type != foxglove_msgs::msg::PointsAnnotation::POINTS) {
          draw_points(points);
        }
      }
    }
    for (const auto & group : annotations) {
      for (const auto & points : group.points) {
        if (points.type == foxglove_msgs::msg::PointsAnnotation::POINTS) {
          draw_points(points);
        }
      }
    }
    if (render_text_) {
      for (const auto & group : annotations) {
        for (const auto & text : group.texts) {
          draw_text(text);
        }
      }
    }
  }

private:
  void set_pixel_unchecked(int x, int y, const OverlayColor & color)
  {
    const std::size_t row = static_cast<std::size_t>(y) * image_.step;
    const std::uint32_t ux = static_cast<std::uint32_t>(x);
    switch (format_) {
      case ImageFormat::kRgb8: {
        const std::size_t base = row + static_cast<std::size_t>(ux) * 3U;
        image_.data[base + 0U] = blend_u8(image_.data[base + 0U], color.r, color.a);
        image_.data[base + 1U] = blend_u8(image_.data[base + 1U], color.g, color.a);
        image_.data[base + 2U] = blend_u8(image_.data[base + 2U], color.b, color.a);
        break;
      }
      case ImageFormat::kBgr8: {
        const std::size_t base = row + static_cast<std::size_t>(ux) * 3U;
        image_.data[base + 0U] = blend_u8(image_.data[base + 0U], color.b, color.a);
        image_.data[base + 1U] = blend_u8(image_.data[base + 1U], color.g, color.a);
        image_.data[base + 2U] = blend_u8(image_.data[base + 2U], color.r, color.a);
        break;
      }
      case ImageFormat::kRgba8: {
        const std::size_t base = row + static_cast<std::size_t>(ux) * 4U;
        image_.data[base + 0U] = blend_u8(image_.data[base + 0U], color.r, color.a);
        image_.data[base + 1U] = blend_u8(image_.data[base + 1U], color.g, color.a);
        image_.data[base + 2U] = blend_u8(image_.data[base + 2U], color.b, color.a);
        image_.data[base + 3U] = blend_u8(image_.data[base + 3U], 255U, color.a);
        break;
      }
      case ImageFormat::kBgra8: {
        const std::size_t base = row + static_cast<std::size_t>(ux) * 4U;
        image_.data[base + 0U] = blend_u8(image_.data[base + 0U], color.b, color.a);
        image_.data[base + 1U] = blend_u8(image_.data[base + 1U], color.g, color.a);
        image_.data[base + 2U] = blend_u8(image_.data[base + 2U], color.r, color.a);
        image_.data[base + 3U] = blend_u8(image_.data[base + 3U], 255U, color.a);
        break;
      }
      case ImageFormat::kMono8: {
        const std::size_t base = row + static_cast<std::size_t>(ux);
        image_.data[base] = blend_u8(image_.data[base], color.y, color.a);
        break;
      }
      case ImageFormat::kYuy2:
      case ImageFormat::kUyvy:
        set_yuv422_pixel_unchecked(x, row, color);
        break;
      case ImageFormat::kUnsupported:
        break;
    }
  }

  void set_yuv422_pixel_unchecked(int x, std::size_t row, const OverlayColor & color)
  {
    const std::uint32_t pair_x = static_cast<std::uint32_t>(x) & ~1U;
    const bool odd = (x & 1) != 0;
    const std::size_t base = row + static_cast<std::size_t>(pair_x) * 2U;
    const bool uyvy = format_ == ImageFormat::kUyvy;
    const std::size_t y_index = uyvy ? base + (odd ? 3U : 1U) : base + (odd ? 2U : 0U);
    const std::size_t u_index = uyvy ? base + 0U : base + 1U;
    const std::size_t v_index = uyvy ? base + 2U : base + 3U;

    image_.data[y_index] = blend_u8(image_.data[y_index], color.y, color.a);
    image_.data[u_index] = blend_u8(image_.data[u_index], color.u, color.a);
    image_.data[v_index] = blend_u8(image_.data[v_index], color.v, color.a);
  }

  void stamp_square(int center_x, int center_y, int radius, const OverlayColor & color)
  {
    if (color.a == 0U) {
      return;
    }

    const int x0 = std::max(0, center_x - radius);
    const int y0 = std::max(0, center_y - radius);
    const int x1 = std::min(static_cast<int>(image_.width) - 1, center_x + radius);
    const int y1 = std::min(static_cast<int>(image_.height) - 1, center_y + radius);
    if (x0 > x1 || y0 > y1) {
      return;
    }

    for (int y = y0; y <= y1; ++y) {
      for (int x = x0; x <= x1; ++x) {
        set_pixel_unchecked(x, y, color);
      }
    }
  }

  void fill_rect(int x0, int y0, int x1, int y1, const OverlayColor & color)
  {
    if (color.a == 0U) {
      return;
    }
    x0 = std::max(0, x0);
    y0 = std::max(0, y0);
    x1 = std::min(static_cast<int>(image_.width) - 1, x1);
    y1 = std::min(static_cast<int>(image_.height) - 1, y1);
    if (x0 > x1 || y0 > y1) {
      return;
    }
    for (int y = y0; y <= y1; ++y) {
      for (int x = x0; x <= x1; ++x) {
        set_pixel_unchecked(x, y, color);
      }
    }
  }

  void draw_scaled_pixel(int x, int y, int scale, const OverlayColor & color)
  {
    fill_rect(x, y, x + scale - 1, y + scale - 1, color);
  }

  void stamp_circle_aa(int center_x, int center_y, double radius, const OverlayColor & color)
  {
    if (color.a == 0U || radius < 0.0) {
      return;
    }

    const int outer_radius = std::max(0, static_cast<int>(std::ceil(radius + 0.5)));
    const int x0 = std::max(0, center_x - outer_radius);
    const int y0 = std::max(0, center_y - outer_radius);
    const int x1 = std::min(static_cast<int>(image_.width) - 1, center_x + outer_radius);
    const int y1 = std::min(static_cast<int>(image_.height) - 1, center_y + outer_radius);
    if (x0 > x1 || y0 > y1) {
      return;
    }

    for (int y = y0; y <= y1; ++y) {
      for (int x = x0; x <= x1; ++x) {
        const double dx = static_cast<double>(x - center_x);
        const double dy = static_cast<double>(y - center_y);
        const double distance = std::sqrt(dx * dx + dy * dy);
        const double coverage = std::clamp(radius + 0.5 - distance, 0.0, 1.0);
        if (coverage > 0.0) {
          set_pixel_unchecked(x, y, with_coverage(color, coverage));
        }
      }
    }
  }

  void draw_line_aa(
    const foxglove_msgs::msg::Point2 & start, const foxglove_msgs::msg::Point2 & end,
    const foxglove_msgs::msg::Color & color, double thickness)
  {
    if (color.a <= 0.0 || thickness <= 0.0) {
      return;
    }

    const double x0 = start.x;
    const double y0 = start.y;
    const double x1 = end.x;
    const double y1 = end.y;
    const double vx = x1 - x0;
    const double vy = y1 - y0;
    const double length_squared = vx * vx + vy * vy;
    const double radius = std::max(0.5, thickness * 0.5);
    const int padding = static_cast<int>(std::ceil(radius + 1.0));
    const int min_x = std::max(0, static_cast<int>(std::floor(std::min(x0, x1))) - padding);
    const int min_y = std::max(0, static_cast<int>(std::floor(std::min(y0, y1))) - padding);
    const int max_x = std::min(
      static_cast<int>(image_.width) - 1, static_cast<int>(std::ceil(std::max(x0, x1))) + padding);
    const int max_y = std::min(
      static_cast<int>(image_.height) - 1, static_cast<int>(std::ceil(std::max(y0, y1))) + padding);
    if (min_x > max_x || min_y > max_y) {
      return;
    }

    const OverlayColor overlay_color = to_overlay_color(color);
    for (int y = min_y; y <= max_y; ++y) {
      for (int x = min_x; x <= max_x; ++x) {
        const double px = static_cast<double>(x);
        const double py = static_cast<double>(y);
        double t = 0.0;
        if (length_squared > 0.0) {
          t = std::clamp(((px - x0) * vx + (py - y0) * vy) / length_squared, 0.0, 1.0);
        }
        const double closest_x = x0 + t * vx;
        const double closest_y = y0 + t * vy;
        const double dx = px - closest_x;
        const double dy = py - closest_y;
        const double distance = std::sqrt(dx * dx + dy * dy);
        const double coverage = std::clamp(radius + 0.5 - distance, 0.0, 1.0);
        if (coverage > 0.0) {
          set_pixel_unchecked(x, y, with_coverage(overlay_color, coverage));
        }
      }
    }
  }

  void draw_line(
    const foxglove_msgs::msg::Point2 & start, const foxglove_msgs::msg::Point2 & end,
    const foxglove_msgs::msg::Color & color, double thickness)
  {
    if (color.a <= 0.0 || thickness <= 0.0) {
      return;
    }
    if (anti_aliasing_) {
      draw_line_aa(start, end, color, thickness);
      return;
    }

    int x0 = static_cast<int>(std::lround(start.x));
    int y0 = static_cast<int>(std::lround(start.y));
    const int x1 = static_cast<int>(std::lround(end.x));
    const int y1 = static_cast<int>(std::lround(end.y));
    const int dx = std::abs(x1 - x0);
    const int dy = -std::abs(y1 - y0);
    const int sx = x0 < x1 ? 1 : -1;
    const int sy = y0 < y1 ? 1 : -1;
    const int radius = std::max(0, (static_cast<int>(std::lround(thickness)) - 1) / 2);
    const OverlayColor overlay_color = to_overlay_color(color);
    int err = dx + dy;

    while (true) {
      stamp_square(x0, y0, radius, overlay_color);
      if (x0 == x1 && y0 == y1) {
        break;
      }
      const int e2 = 2 * err;
      if (e2 >= dy) {
        err += dy;
        x0 += sx;
      }
      if (e2 <= dx) {
        err += dx;
        y0 += sy;
      }
    }
  }

  void draw_point(
    const foxglove_msgs::msg::Point2 & point, const foxglove_msgs::msg::Color & outline_color,
    const foxglove_msgs::msg::Color & fill_color, double thickness)
  {
    if (thickness <= 0.0) {
      return;
    }

    const int center_x = static_cast<int>(std::lround(point.x));
    const int center_y = static_cast<int>(std::lround(point.y));
    const int radius = std::max(0, static_cast<int>(std::lround(thickness)));

    if (outline_color.a > 0.0) {
      if (anti_aliasing_) {
        stamp_circle_aa(
          center_x, center_y, static_cast<double>(radius), to_overlay_color(outline_color));
      } else {
        stamp_square(center_x, center_y, radius, to_overlay_color(outline_color));
      }
    }
    if (fill_color.a > 0.0) {
      const int fill_radius = outline_color.a > 0.0 ? std::max(0, radius - 1) : radius;
      if (anti_aliasing_) {
        stamp_circle_aa(
          center_x, center_y, static_cast<double>(fill_radius), to_overlay_color(fill_color));
      } else {
        stamp_square(center_x, center_y, fill_radius, to_overlay_color(fill_color));
      }
    }
  }

  void draw_text(const foxglove_msgs::msg::TextAnnotation & text)
  {
    if (text.text.empty() || text.font_size <= 0.0 || text.text_color.a <= 0.0) {
      return;
    }

    constexpr int glyph_width = 5;
    constexpr int glyph_height = 7;
    constexpr int glyph_spacing = 1;
    const int scale = std::max(1, static_cast<int>(std::floor(text.font_size / glyph_height)));
    const int char_advance = (glyph_width + glyph_spacing) * scale;
    const int text_width = std::max(0, static_cast<int>(text.text.size()) * char_advance - scale);
    const int text_height = glyph_height * scale;
    const int left = static_cast<int>(std::lround(text.position.x));
    const int top = static_cast<int>(std::lround(text.position.y)) - text_height;
    const int padding = std::max(1, scale);

    if (text.background_color.a > 0.0) {
      fill_rect(
        left - padding, top - padding, left + text_width + padding - 1,
        top + text_height + padding - 1, to_overlay_color(text.background_color));
    }

    const OverlayColor text_color = to_overlay_color(text.text_color);
    int cursor_x = left;
    for (const char raw_char : text.text) {
      const auto & rows = glyph_rows(normalize_text_char(raw_char));
      for (int row = 0; row < glyph_height; ++row) {
        for (int col = 0; col < glyph_width; ++col) {
          const bool set =
            (rows[static_cast<std::size_t>(row)] & (1U << (glyph_width - 1 - col))) != 0U;
          if (set) {
            draw_scaled_pixel(cursor_x + col * scale, top + row * scale, scale, text_color);
          }
        }
      }
      cursor_x += char_advance;
    }
  }

  void draw_segment(
    const foxglove_msgs::msg::PointsAnnotation & annotation, std::size_t a, std::size_t b,
    std::size_t segment_index)
  {
    if (a >= annotation.points.size() || b >= annotation.points.size()) {
      return;
    }
    draw_line(
      annotation.points[a], annotation.points[b], segment_color(annotation, segment_index),
      annotation.thickness);
  }

  void draw_points(const foxglove_msgs::msg::PointsAnnotation & annotation)
  {
    using foxglove_msgs::msg::PointsAnnotation;

    if (!has_drawable_points(annotation)) {
      return;
    }

    if (annotation.type == PointsAnnotation::POINTS) {
      for (std::size_t i = 0; i < annotation.points.size(); ++i) {
        draw_point(
          annotation.points[i], point_color(annotation, i, false), point_color(annotation, i, true),
          annotation.thickness);
      }
      return;
    }

    if (annotation.type == PointsAnnotation::LINE_LIST) {
      for (std::size_t i = 0, segment = 0; i + 1 < annotation.points.size(); i += 2, ++segment) {
        draw_segment(annotation, i, i + 1, segment);
      }
    } else if (annotation.type == PointsAnnotation::LINE_STRIP) {
      for (std::size_t i = 0; i + 1 < annotation.points.size(); ++i) {
        draw_segment(annotation, i, i + 1, i);
      }
    } else if (annotation.type == PointsAnnotation::LINE_LOOP) {
      for (std::size_t i = 0; i + 1 < annotation.points.size(); ++i) {
        draw_segment(annotation, i, i + 1, i);
      }
      if (annotation.points.size() > 2) {
        draw_segment(annotation, annotation.points.size() - 1, 0, annotation.points.size() - 1);
      }
    }
  }

  sensor_msgs::msg::Image & image_;
  ImageFormat format_;
  bool anti_aliasing_{false};
  bool render_text_{false};
};

class ImageAnnotationsRendererNode : public rclcpp::Node
{
public:
  explicit ImageAnnotationsRendererNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("image_annotations_renderer", options)
  {
    image_topic_ = declare_parameter<std::string>("image_topic", "/image_raw");
    rendered_image_topic_ =
      declare_parameter<std::string>("rendered_image_topic", "/image_raw/rendered");
    annotation_topics_ =
      declare_parameter<std::vector<std::string>>("annotation_topics", std::vector<std::string>{});
    max_annotation_age_ms_ = declare_parameter<std::int64_t>("max_annotation_age_ms", 250);
    image_qos_reliability_ = declare_parameter<std::string>("image_qos_reliability", "best_effort");
    annotation_qos_reliability_ =
      declare_parameter<std::string>("annotation_qos_reliability", "best_effort");
    qos_depth_ = declare_parameter<std::int64_t>("qos_depth", 1);
    anti_aliasing_ = declare_parameter<bool>("anti_aliasing", false);
    render_text_ = declare_parameter<bool>("render_text", false);

    rendered_image_publisher_ = create_publisher<sensor_msgs::msg::Image>(
      rendered_image_topic_, make_qos(image_qos_reliability_));

    latest_annotations_.resize(annotation_topics_.size());
    annotation_subscriptions_.reserve(annotation_topics_.size());
    for (std::size_t i = 0; i < annotation_topics_.size(); ++i) {
      const std::string topic = annotation_topics_[i];
      annotation_subscriptions_.push_back(
        create_subscription<foxglove_msgs::msg::ImageAnnotations>(
          topic, make_qos(annotation_qos_reliability_),
          [this, i](foxglove_msgs::msg::ImageAnnotations::ConstSharedPtr msg) {
            std::lock_guard<std::mutex> lock(annotation_mutex_);
            latest_annotations_[i] = StoredAnnotations{std::move(msg), now()};
          }));
    }

    image_subscription_ = create_subscription<sensor_msgs::msg::Image>(
      image_topic_, make_qos(image_qos_reliability_),
      [this](sensor_msgs::msg::Image::ConstSharedPtr msg) { image_callback(std::move(msg)); });

    RCLCPP_INFO(get_logger(), "Image annotation renderer backend: direct raw CPU overwrite");
    RCLCPP_INFO(
      get_logger(), "Image annotation renderer anti-aliasing: %s", anti_aliasing_ ? "on" : "off");
    RCLCPP_INFO(get_logger(), "Image annotation renderer text: %s", render_text_ ? "on" : "off");
    RCLCPP_INFO(get_logger(), "Subscribing to image topic: %s", image_topic_.c_str());
    RCLCPP_INFO(get_logger(), "Publishing rendered images to: %s", rendered_image_topic_.c_str());
    for (const auto & topic : annotation_topics_) {
      RCLCPP_INFO(get_logger(), "Subscribing to annotation topic: %s", topic.c_str());
    }
  }

private:
  rclcpp::QoS make_qos(const std::string & reliability) const
  {
    rclcpp::QoS qos(rclcpp::KeepLast(std::max<std::int64_t>(1, qos_depth_)));
    if (reliability == "reliable") {
      qos.reliable();
    } else {
      qos.best_effort();
    }
    qos.durability_volatile();
    return qos;
  }

  bool is_annotation_fresh(
    const foxglove_msgs::msg::ImageAnnotations & annotations, const rclcpp::Time & received_time,
    const sensor_msgs::msg::Image & image) const
  {
    if (max_annotation_age_ms_ < 0) {
      return true;
    }

    const bool annotation_is_stamped = !is_zero_time(annotations.timestamp);
    const std::int64_t reference = annotation_is_stamped && !is_zero_time(image.header.stamp)
                                     ? to_nsec(image.header.stamp)
                                     : now().nanoseconds();
    const std::int64_t annotation_time =
      annotation_is_stamped ? to_nsec(annotations.timestamp) : received_time.nanoseconds();
    const std::int64_t delta_ns = reference - annotation_time;
    const std::int64_t age_ns = delta_ns < 0 ? -delta_ns : delta_ns;
    return age_ns <= max_annotation_age_ms_ * 1000000LL;
  }

  std::vector<foxglove_msgs::msg::ImageAnnotations> snapshot_annotations(
    const sensor_msgs::msg::Image & image)
  {
    std::vector<foxglove_msgs::msg::ImageAnnotations> snapshot;
    std::lock_guard<std::mutex> lock(annotation_mutex_);
    snapshot.reserve(latest_annotations_.size());
    for (const auto & stored_annotations : latest_annotations_) {
      if (
        stored_annotations.annotations &&
        is_annotation_fresh(
          *stored_annotations.annotations, stored_annotations.received_time, image)) {
        snapshot.push_back(*stored_annotations.annotations);
      }
    }
    return snapshot;
  }

  void image_callback(sensor_msgs::msg::Image::ConstSharedPtr msg)
  {
    if (!msg) {
      return;
    }

    auto annotations = snapshot_annotations(*msg);
    if (!has_drawable_points(annotations) && !(render_text_ && has_drawable_texts(annotations))) {
      rendered_image_publisher_->publish(std::make_unique<sensor_msgs::msg::Image>(*msg));
      return;
    }

    const ImageFormat format = image_format(msg->encoding);
    std::string error;
    if (!validate_image(*msg, format, error)) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Cannot draw image annotations directly into '%s' (%s); publishing input unchanged.",
        msg->encoding.c_str(), error.c_str());
      rendered_image_publisher_->publish(std::make_unique<sensor_msgs::msg::Image>(*msg));
      return;
    }

    auto output = std::make_unique<sensor_msgs::msg::Image>(*msg);
    RawImagePainter painter(*output, format, anti_aliasing_, render_text_);
    painter.draw(annotations);
    rendered_image_publisher_->publish(std::move(output));
  }

  std::string image_topic_;
  std::string rendered_image_topic_;
  std::vector<std::string> annotation_topics_;
  std::string image_qos_reliability_;
  std::string annotation_qos_reliability_;
  std::int64_t max_annotation_age_ms_{250};
  std::int64_t qos_depth_{1};
  bool anti_aliasing_{false};
  bool render_text_{false};

  std::mutex annotation_mutex_;
  std::vector<StoredAnnotations> latest_annotations_;
  std::vector<rclcpp::Subscription<foxglove_msgs::msg::ImageAnnotations>::SharedPtr>
    annotation_subscriptions_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_subscription_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr rendered_image_publisher_;
};

}  // namespace foxglove_keypoint_publisher

#ifndef FOXGLOVE_KEYPOINT_PUBLISHER_BUILD_STANDALONE
RCLCPP_COMPONENTS_REGISTER_NODE(foxglove_keypoint_publisher::ImageAnnotationsRendererNode)
#endif

#ifdef FOXGLOVE_KEYPOINT_PUBLISHER_BUILD_STANDALONE
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int exit_code = 0;
  try {
    rclcpp::spin(std::make_shared<foxglove_keypoint_publisher::ImageAnnotationsRendererNode>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("image_annotations_renderer"), "%s", e.what());
    exit_code = 1;
  }
  rclcpp::shutdown();
  return exit_code;
}
#endif
