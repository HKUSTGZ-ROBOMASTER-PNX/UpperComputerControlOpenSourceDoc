#include "loop_test/LoopTestReport.hpp"

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <limits>
#include <numeric>
#include <sstream>
#include <stdexcept>
#include <string>
#include <sys/stat.h>
#include <sys/types.h>
#include <vector>

namespace soem_interface_examples
{
  namespace
  {
    struct NumericStats
    {
      std::size_t count = 0;
      double min = 0.0;
      double max = 0.0;
      double mean = 0.0;
      double variance = 0.0;
      double stddev = 0.0;
      double p50 = 0.0;
      double p90 = 0.0;
      double p95 = 0.0;
      double p99 = 0.0;
    };

    struct ChartSeries
    {
      std::string name;
      std::string color;
      std::vector<double> values;
    };

    struct ReportStats
    {
      std::size_t total_samples = 0;
      std::size_t matched_samples = 0;
      std::size_t mismatched_samples = 0;
      double success_rate = 0.0;
      NumericStats latency_stats;
      NumericStats write_stats;
      NumericStats read_stats;
      NumericStats update_total_stats;
      NumericStats period_stats;
      std::vector<double> matched_latencies;
      std::vector<double> sequence_deltas;
      std::vector<double> write_values;
      std::vector<double> read_values;
      std::vector<double> update_total_values;
      std::vector<double> period_values;
    };

    struct ImageTheme
    {
      cv::Scalar background{232, 240, 245};
      cv::Scalar panel{248, 253, 255};
      cv::Scalar panel_header{226, 237, 245};
      cv::Scalar accent{45, 95, 201};
      cv::Scalar accent_alt{50, 106, 207};
      cv::Scalar orange{45, 95, 201};
      cv::Scalar blue{210, 125, 45};
      cv::Scalar green{87, 139, 46};
      cv::Scalar purple{184, 63, 143};
      cv::Scalar red{72, 58, 178};
      cv::Scalar histogram{50, 106, 207};
      cv::Scalar text{29, 27, 24};
      cv::Scalar muted_text{92, 89, 83};
      cv::Scalar border{214, 224, 232};
      cv::Scalar grid{220, 228, 234};
      cv::Scalar success{87, 139, 46};
      cv::Scalar warning{55, 111, 213};
    };

    std::string joinPath(const std::string &left, const std::string &right)
    {
      if (left.empty())
      {
        return right;
      }
      if (right.empty())
      {
        return left;
      }
      if (left.back() == '/')
      {
        return left + right;
      }
      return left + "/" + right;
    }

    bool ensureDirectory(const std::string &path)
    {
      if (path.empty())
      {
        return false;
      }

      std::string current_path;
      if (path.front() == '/')
      {
        current_path = "/";
      }

      std::stringstream stream(path);
      std::string component;
      while (std::getline(stream, component, '/'))
      {
        if (component.empty())
        {
          continue;
        }

        if (!current_path.empty() && current_path.back() != '/')
        {
          current_path += "/";
        }
        current_path += component;

        struct stat info
        {
        };

        if (stat(current_path.c_str(), &info) == 0)
        {
          if (!S_ISDIR(info.st_mode))
          {
            return false;
          }
          continue;
        }

        if (mkdir(current_path.c_str(), 0755) != 0 && errno != EEXIST)
        {
          return false;
        }
      }

      return true;
    }

    double computePercentile(const std::vector<double> &sorted_values, const double percentile)
    {
      if (sorted_values.empty())
      {
        return 0.0;
      }

      if (sorted_values.size() == 1)
      {
        return sorted_values.front();
      }

      const double clamped = std::max(0.0, std::min(1.0, percentile));
      const double position = clamped * static_cast<double>(sorted_values.size() - 1);
      const std::size_t lower_index = static_cast<std::size_t>(std::floor(position));
      const std::size_t upper_index = static_cast<std::size_t>(std::ceil(position));
      const double fraction = position - static_cast<double>(lower_index);
      return sorted_values[lower_index] +
             (sorted_values[upper_index] - sorted_values[lower_index]) * fraction;
    }

    NumericStats computeStats(const std::vector<double> &values)
    {
      NumericStats stats;
      stats.count = values.size();
      if (values.empty())
      {
        return stats;
      }

      const auto minmax = std::minmax_element(values.begin(), values.end());
      stats.min = *minmax.first;
      stats.max = *minmax.second;
      stats.mean = std::accumulate(values.begin(), values.end(), 0.0) / static_cast<double>(values.size());

      if (values.size() > 1)
      {
        double squared_sum = 0.0;
        for (const double value : values)
        {
          const double diff = value - stats.mean;
          squared_sum += diff * diff;
        }
        stats.variance = squared_sum / static_cast<double>(values.size() - 1);
        stats.stddev = std::sqrt(stats.variance);
      }

      std::vector<double> sorted_values = values;
      std::sort(sorted_values.begin(), sorted_values.end());
      stats.p50 = computePercentile(sorted_values, 0.50);
      stats.p90 = computePercentile(sorted_values, 0.90);
      stats.p95 = computePercentile(sorted_values, 0.95);
      stats.p99 = computePercentile(sorted_values, 0.99);
      return stats;
    }

    std::string formatDouble(const double value, const int precision = 3)
    {
      std::ostringstream stream;
      stream << std::fixed << std::setprecision(precision) << value;
      return stream.str();
    }

    std::string escapeHtml(const std::string &text)
    {
      std::string escaped;
      escaped.reserve(text.size());
      for (const char ch : text)
      {
        switch (ch)
        {
        case '&':
          escaped += "&amp;";
          break;
        case '<':
          escaped += "&lt;";
          break;
        case '>':
          escaped += "&gt;";
          break;
        case '"':
          escaped += "&quot;";
          break;
        default:
          escaped.push_back(ch);
          break;
        }
      }
      return escaped;
    }

    std::string quoteCsv(const std::string &text)
    {
      bool needs_quotes = false;
      std::string escaped;
      escaped.reserve(text.size());
      for (const char ch : text)
      {
        if (ch == '"' || ch == ',' || ch == '\n')
        {
          needs_quotes = true;
        }
        if (ch == '"')
        {
          escaped += "\"\"";
        }
        else
        {
          escaped.push_back(ch);
        }
      }
      if (!needs_quotes)
      {
        return escaped;
      }
      return "\"" + escaped + "\"";
    }

    std::string bytesToHex(const std::array<uint8_t, 8> &bytes)
    {
      std::ostringstream stream;
      stream << std::hex << std::uppercase << std::setfill('0');
      for (std::size_t index = 0; index < bytes.size(); ++index)
      {
        if (index > 0)
        {
          stream << ' ';
        }
        stream << std::setw(2) << static_cast<int>(bytes[index]);
      }
      return stream.str();
    }

    std::string bytesToHex(const std::array<uint8_t, 3> &bytes)
    {
      std::ostringstream stream;
      stream << std::hex << std::uppercase << std::setfill('0');
      for (std::size_t index = 0; index < bytes.size(); ++index)
      {
        if (index > 0)
        {
          stream << ' ';
        }
        stream << std::setw(2) << static_cast<int>(bytes[index]);
      }
      return stream.str();
    }

    ReportStats buildReportStats(const std::vector<LoopbackObservation> &loop_samples,
                                 const std::vector<CycleTimingObservation> &cycle_timings)
    {
      ReportStats stats;
      stats.total_samples = loop_samples.size();

      for (const LoopbackObservation &sample : loop_samples)
      {
        const double delta = static_cast<double>(static_cast<int64_t>(sample.received_sequence) -
                                                 static_cast<int64_t>(sample.expected_sequence));
        stats.sequence_deltas.push_back(delta);

        if (sample.matched)
        {
          ++stats.matched_samples;
          stats.matched_latencies.push_back(sample.loop_latency_us);
        }
        else
        {
          ++stats.mismatched_samples;
        }
      }

      if (stats.total_samples > 0)
      {
        stats.success_rate = 100.0 * static_cast<double>(stats.matched_samples) /
                             static_cast<double>(stats.total_samples);
      }

      for (const CycleTimingObservation &timing : cycle_timings)
      {
        stats.write_values.push_back(timing.write_us);
        stats.read_values.push_back(timing.read_us);
        stats.update_total_values.push_back(timing.update_total_us);
        stats.period_values.push_back(timing.loop_period_us);
      }

      stats.latency_stats = computeStats(stats.matched_latencies);
      stats.write_stats = computeStats(stats.write_values);
      stats.read_stats = computeStats(stats.read_values);
      stats.update_total_stats = computeStats(stats.update_total_values);
      stats.period_stats = computeStats(stats.period_values);
      return stats;
    }

    cv::Scalar colorFromHex(const std::string &hex)
    {
      if (hex.size() != 7 || hex.front() != '#')
      {
        return cv::Scalar(0, 0, 0);
      }

      const int red = std::stoi(hex.substr(1, 2), nullptr, 16);
      const int green = std::stoi(hex.substr(3, 2), nullptr, 16);
      const int blue = std::stoi(hex.substr(5, 2), nullptr, 16);
      return cv::Scalar(blue, green, red);
    }

    std::vector<double> downsampleSeries(const std::vector<double> &values, const std::size_t max_points)
    {
      if (values.size() <= max_points || max_points < 2)
      {
        return values;
      }

      std::vector<double> sampled;
      sampled.reserve(max_points);
      for (std::size_t index = 0; index < max_points; ++index)
      {
        const std::size_t source_index = static_cast<std::size_t>(
            std::llround(static_cast<long double>(index) * static_cast<long double>(values.size() - 1) /
                         static_cast<long double>(max_points - 1)));
        sampled.push_back(values[source_index]);
      }
      return sampled;
    }

    std::string truncateText(const std::string &text, const std::size_t max_chars)
    {
      if (text.size() <= max_chars)
      {
        return text;
      }
      if (max_chars <= 3)
      {
        return text.substr(0, max_chars);
      }
      return text.substr(0, max_chars - 3) + "...";
    }

    void drawPanel(cv::Mat &image,
                   const cv::Rect &rect,
                   const ImageTheme &theme,
                   const std::string &title,
                   const std::string &subtitle = "")
    {
      cv::rectangle(image, rect, theme.panel, cv::FILLED);
      cv::rectangle(image, rect, theme.border, 2);

      const cv::Rect header_rect(rect.x, rect.y, rect.width, 50);
      cv::rectangle(image, header_rect, theme.panel_header, cv::FILLED);
      cv::line(image, cv::Point(rect.x, rect.y + 50), cv::Point(rect.x + rect.width, rect.y + 50), theme.border, 1);

      cv::putText(image, title, cv::Point(rect.x + 18, rect.y + 30), cv::FONT_HERSHEY_SIMPLEX, 0.78, theme.text, 2, cv::LINE_AA);
      if (!subtitle.empty())
      {
        cv::putText(image, subtitle, cv::Point(rect.x + 18, rect.y + 72), cv::FONT_HERSHEY_SIMPLEX, 0.50, theme.muted_text, 1, cv::LINE_AA);
      }
    }

    void drawCard(cv::Mat &image,
                  const cv::Rect &rect,
                  const ImageTheme &theme,
                  const std::string &title,
                  const std::string &value,
                  const cv::Scalar &accent)
    {
      cv::rectangle(image, rect, theme.panel, cv::FILLED);
      cv::rectangle(image, rect, theme.border, 2);
      cv::Rect top_band(rect.x, rect.y, rect.width, 10);
      cv::rectangle(image, top_band, accent, cv::FILLED);
      cv::putText(image, title, cv::Point(rect.x + 18, rect.y + 48), cv::FONT_HERSHEY_SIMPLEX, 0.55, theme.muted_text, 1, cv::LINE_AA);
      cv::putText(image, value, cv::Point(rect.x + 18, rect.y + 96), cv::FONT_HERSHEY_SIMPLEX, 0.95, theme.text, 2, cv::LINE_AA);
    }

    void drawLegend(cv::Mat &image,
                    const cv::Point &origin,
                    const std::vector<ChartSeries> &series,
                    const ImageTheme &theme)
    {
      int x = origin.x;
      for (const ChartSeries &item : series)
      {
        const cv::Scalar color = colorFromHex(item.color);
        cv::rectangle(image, cv::Rect(x, origin.y - 10, 18, 18), color, cv::FILLED);
        cv::rectangle(image, cv::Rect(x, origin.y - 10, 18, 18), theme.border, 1);
        cv::putText(image, item.name, cv::Point(x + 28, origin.y + 4), cv::FONT_HERSHEY_SIMPLEX, 0.50, theme.muted_text, 1, cv::LINE_AA);
        x += 180;
      }
    }

    void drawLineChart(cv::Mat &image,
                       const cv::Rect &rect,
                       const ImageTheme &theme,
                       const std::string &title,
                       const std::string &subtitle,
                       const std::vector<ChartSeries> &series)
    {
      drawPanel(image, rect, theme, title, subtitle);

      const cv::Rect plot(rect.x + 70, rect.y + 122, rect.width - 98, rect.height - 164);
      std::vector<ChartSeries> sampled_series;
      sampled_series.reserve(series.size());
      std::size_t max_points = 0;
      double min_value = std::numeric_limits<double>::max();
      double max_value = std::numeric_limits<double>::lowest();

      for (const ChartSeries &item : series)
      {
        ChartSeries sampled = item;
        sampled.values = downsampleSeries(item.values, static_cast<std::size_t>(std::max(32, plot.width)));
        max_points = std::max(max_points, sampled.values.size());
        for (const double value : sampled.values)
        {
          min_value = std::min(min_value, value);
          max_value = std::max(max_value, value);
        }
        sampled_series.push_back(std::move(sampled));
      }

      if (max_points == 0 || min_value == std::numeric_limits<double>::max())
      {
        cv::putText(image, "No data", cv::Point(rect.x + 22, rect.y + 110), cv::FONT_HERSHEY_SIMPLEX, 0.66, theme.muted_text, 1, cv::LINE_AA);
        return;
      }

      if (std::abs(max_value - min_value) < 1e-9)
      {
        min_value -= 1.0;
        max_value += 1.0;
      }

      for (int step = 0; step <= 4; ++step)
      {
        const double ratio = static_cast<double>(step) / 4.0;
        const int y = plot.y + static_cast<int>(std::lround(ratio * plot.height));
        const double value = max_value - ratio * (max_value - min_value);
        cv::line(image, cv::Point(plot.x, y), cv::Point(plot.x + plot.width, y), theme.grid, 1, cv::LINE_AA);
        cv::putText(image,
                    formatDouble(value),
                    cv::Point(rect.x + 10, y + 4),
                    cv::FONT_HERSHEY_SIMPLEX,
                    0.44,
                    theme.muted_text,
                    1,
                    cv::LINE_AA);
      }

      cv::rectangle(image, plot, theme.border, 1);
      drawLegend(image, cv::Point(rect.x + 20, rect.y + 104), sampled_series, theme);

      auto mapPoint = [&](const std::size_t index, const std::size_t count, const double value) {
        const double x_ratio = count <= 1 ? 0.0 : static_cast<double>(index) / static_cast<double>(count - 1);
        const double y_ratio = (value - min_value) / (max_value - min_value);
        const int x = plot.x + static_cast<int>(std::lround(x_ratio * plot.width));
        const int y = plot.y + plot.height - static_cast<int>(std::lround(y_ratio * plot.height));
        return cv::Point(x, y);
      };

      for (const ChartSeries &item : sampled_series)
      {
        if (item.values.empty())
        {
          continue;
        }

        std::vector<cv::Point> points;
        points.reserve(item.values.size());
        for (std::size_t index = 0; index < item.values.size(); ++index)
        {
          points.push_back(mapPoint(index, item.values.size(), item.values[index]));
        }

        const cv::Scalar color = colorFromHex(item.color);
        if (points.size() == 1)
        {
          cv::circle(image, points.front(), 3, color, cv::FILLED, cv::LINE_AA);
        }
        else
        {
          cv::polylines(image, points, false, color, 2, cv::LINE_AA);
        }
      }

      cv::putText(image, "0", cv::Point(plot.x, plot.y + plot.height + 24), cv::FONT_HERSHEY_SIMPLEX, 0.44, theme.muted_text, 1, cv::LINE_AA);
      cv::putText(image,
                  std::to_string(max_points / 2),
                  cv::Point(plot.x + plot.width / 2 - 12, plot.y + plot.height + 24),
                  cv::FONT_HERSHEY_SIMPLEX,
                  0.44,
                  theme.muted_text,
                  1,
                  cv::LINE_AA);
      cv::putText(image,
                  std::to_string(max_points - 1),
                  cv::Point(plot.x + plot.width - 46, plot.y + plot.height + 24),
                  cv::FONT_HERSHEY_SIMPLEX,
                  0.44,
                  theme.muted_text,
                  1,
                  cv::LINE_AA);
    }

    void drawHistogramChart(cv::Mat &image,
                            const cv::Rect &rect,
                            const ImageTheme &theme,
                            const std::string &title,
                            const std::string &subtitle,
                            const std::vector<double> &values,
                            const cv::Scalar &bar_color)
    {
      drawPanel(image, rect, theme, title, subtitle);

      const cv::Rect plot(rect.x + 70, rect.y + 96, rect.width - 98, rect.height - 138);
      if (values.empty())
      {
        cv::putText(image, "No data", cv::Point(rect.x + 22, rect.y + 110), cv::FONT_HERSHEY_SIMPLEX, 0.66, theme.muted_text, 1, cv::LINE_AA);
        return;
      }

      const auto minmax = std::minmax_element(values.begin(), values.end());
      double min_value = *minmax.first;
      double max_value = *minmax.second;
      if (std::abs(max_value - min_value) < 1e-9)
      {
        max_value += 1.0;
      }

      const std::size_t bin_count = std::min<std::size_t>(28, std::max<std::size_t>(8, static_cast<std::size_t>(std::sqrt(values.size()))));
      std::vector<std::size_t> bins(bin_count, 0);
      for (const double value : values)
      {
        std::size_t index = static_cast<std::size_t>(
            ((value - min_value) / (max_value - min_value)) * static_cast<double>(bin_count - 1));
        index = std::min(index, bin_count - 1);
        ++bins[index];
      }

      const std::size_t max_bin = *std::max_element(bins.begin(), bins.end());
      for (int step = 0; step <= 4; ++step)
      {
        const double ratio = static_cast<double>(step) / 4.0;
        const int y = plot.y + static_cast<int>(std::lround(ratio * plot.height));
        const double value = (1.0 - ratio) * static_cast<double>(max_bin);
        cv::line(image, cv::Point(plot.x, y), cv::Point(plot.x + plot.width, y), theme.grid, 1, cv::LINE_AA);
        cv::putText(image,
                    formatDouble(value, 0),
                    cv::Point(rect.x + 10, y + 4),
                    cv::FONT_HERSHEY_SIMPLEX,
                    0.44,
                    theme.muted_text,
                    1,
                    cv::LINE_AA);
      }

      cv::rectangle(image, plot, theme.border, 1);
      const double bar_width = static_cast<double>(plot.width) / static_cast<double>(bin_count);
      for (std::size_t index = 0; index < bin_count; ++index)
      {
        const double ratio = max_bin == 0 ? 0.0 : static_cast<double>(bins[index]) / static_cast<double>(max_bin);
        const int bar_height = static_cast<int>(std::lround(ratio * plot.height));
        const int x = plot.x + static_cast<int>(std::lround(index * bar_width));
        const int y = plot.y + plot.height - bar_height;
        const int width = std::max(1, static_cast<int>(std::lround(bar_width)) - 2);
        cv::rectangle(image, cv::Rect(x + 1, y, width, bar_height), bar_color, cv::FILLED);
      }

      cv::putText(image, formatDouble(min_value), cv::Point(plot.x, plot.y + plot.height + 24), cv::FONT_HERSHEY_SIMPLEX, 0.44, theme.muted_text, 1, cv::LINE_AA);
      cv::putText(image, formatDouble(max_value), cv::Point(plot.x + plot.width - 70, plot.y + plot.height + 24), cv::FONT_HERSHEY_SIMPLEX, 0.44, theme.muted_text, 1, cv::LINE_AA);
    }

    void drawStatsTableImage(cv::Mat &image,
                             const cv::Rect &rect,
                             const ImageTheme &theme,
                             const ReportStats &stats)
    {
      drawPanel(image, rect, theme, "Statistics", "Key metrics for loop latency and bus update timing.");

      const int start_y = rect.y + 96;
      const int row_height = 48;
      const int x_metric = rect.x + 20;
      const int x_mean = rect.x + 290;
      const int x_std = rect.x + 480;
      const int x_var = rect.x + 650;
      const int x_p99 = rect.x + 835;
      const int x_max = rect.x + 1010;

      cv::putText(image, "Metric", cv::Point(x_metric, start_y), cv::FONT_HERSHEY_SIMPLEX, 0.52, theme.text, 2, cv::LINE_AA);
      cv::putText(image, "Mean", cv::Point(x_mean, start_y), cv::FONT_HERSHEY_SIMPLEX, 0.52, theme.text, 2, cv::LINE_AA);
      cv::putText(image, "Std", cv::Point(x_std, start_y), cv::FONT_HERSHEY_SIMPLEX, 0.52, theme.text, 2, cv::LINE_AA);
      cv::putText(image, "Var", cv::Point(x_var, start_y), cv::FONT_HERSHEY_SIMPLEX, 0.52, theme.text, 2, cv::LINE_AA);
      cv::putText(image, "P99", cv::Point(x_p99, start_y), cv::FONT_HERSHEY_SIMPLEX, 0.52, theme.text, 2, cv::LINE_AA);
      cv::putText(image, "Max", cv::Point(x_max, start_y), cv::FONT_HERSHEY_SIMPLEX, 0.52, theme.text, 2, cv::LINE_AA);

      const std::vector<std::pair<std::string, NumericStats>> rows{
          {"Loop latency (us)", stats.latency_stats},
          {"updateWrite (us)", stats.write_stats},
          {"updateRead (us)", stats.read_stats},
          {"Update total (us)", stats.update_total_stats},
          {"Loop period (us)", stats.period_stats},
      };

      for (std::size_t index = 0; index < rows.size(); ++index)
      {
        const int y = start_y + static_cast<int>((index + 1) * row_height);
        cv::line(image, cv::Point(rect.x + 18, y - 26), cv::Point(rect.x + rect.width - 18, y - 26), theme.grid, 1, cv::LINE_AA);
        cv::putText(image, rows[index].first, cv::Point(x_metric, y), cv::FONT_HERSHEY_SIMPLEX, 0.54, theme.text, 1, cv::LINE_AA);
        cv::putText(image, formatDouble(rows[index].second.mean), cv::Point(x_mean, y), cv::FONT_HERSHEY_SIMPLEX, 0.52, theme.muted_text, 1, cv::LINE_AA);
        cv::putText(image, formatDouble(rows[index].second.stddev), cv::Point(x_std, y), cv::FONT_HERSHEY_SIMPLEX, 0.52, theme.muted_text, 1, cv::LINE_AA);
        cv::putText(image, formatDouble(rows[index].second.variance), cv::Point(x_var, y), cv::FONT_HERSHEY_SIMPLEX, 0.52, theme.muted_text, 1, cv::LINE_AA);
        cv::putText(image, formatDouble(rows[index].second.p99), cv::Point(x_p99, y), cv::FONT_HERSHEY_SIMPLEX, 0.52, theme.muted_text, 1, cv::LINE_AA);
        cv::putText(image, formatDouble(rows[index].second.max), cv::Point(x_max, y), cv::FONT_HERSHEY_SIMPLEX, 0.52, theme.muted_text, 1, cv::LINE_AA);
      }
    }

    void drawInfoPanel(cv::Mat &image,
                       const cv::Rect &rect,
                       const ImageTheme &theme,
                       const LoopTestRunConfig &config,
                       const ReportStats &stats)
    {
      drawPanel(image, rect, theme, "Run info", "OpenCV summary image. CSV and summary.txt keep the full detail.");

      int y = rect.y + 98;
      const int line_height = 38;
      const std::vector<std::string> lines{
          "Run ID: " + config.run_id,
          "Bus: " + config.bus_name + "    Slave: " + config.slave_name + " (" + std::to_string(config.slave_address) + ")",
          "Rate: " + formatDouble(config.rate_hz, 1) + " Hz    Warmup: " + std::to_string(config.warmup_cycles),
          "Duration: " + formatDouble(config.actual_measurement_duration_sec, 3) + " s / configured " + formatDouble(config.measurement_duration_sec, 2) + " s",
          "Samples: " + std::to_string(stats.total_samples) + "    Matched: " + std::to_string(stats.matched_samples) + "    Mismatched: " + std::to_string(stats.mismatched_samples),
          "Success rate: " + formatDouble(stats.success_rate, 2) + " %",
          "Loop latency mean/std/p99: " + formatDouble(stats.latency_stats.mean) + " / " + formatDouble(stats.latency_stats.stddev) + " / " + formatDouble(stats.latency_stats.p99) + " us",
          "Output: " + truncateText(config.output_directory, 54),
          "Interpretation: success rate near 100% and stable p99 imply a valid next-cycle loopback.",
      };

      for (const std::string &line : lines)
      {
        cv::putText(image, line, cv::Point(rect.x + 20, y), cv::FONT_HERSHEY_SIMPLEX, 0.55, theme.text, 1, cv::LINE_AA);
        y += line_height;
      }
    }

    void writeImageReport(const std::string &path,
                          const LoopTestRunConfig &config,
                          const ReportStats &stats)
    {
      const ImageTheme theme;
      const int width = 2200;
      const int height = 1760;
      cv::Mat image(height, width, CV_8UC3, theme.background);

      cv::putText(image, "EtherCAT Loop Test Report", cv::Point(60, 74), cv::FONT_HERSHEY_SIMPLEX, 1.4, theme.text, 3, cv::LINE_AA);
      cv::putText(image,
                  "Master sends deterministic LOOP_TEST payloads and checks whether the slave echoes them back in the next cycle.",
                  cv::Point(60, 112),
                  cv::FONT_HERSHEY_SIMPLEX,
                  0.66,
                  theme.muted_text,
                  1,
                  cv::LINE_AA);

      const int margin_x = 60;
      const int card_y = 150;
      const int card_h = 120;
      const int card_gap = 16;
      const int card_w = (width - 2 * margin_x - 5 * card_gap) / 6;

      drawCard(image, cv::Rect(margin_x + 0 * (card_w + card_gap), card_y, card_w, card_h), theme, "Samples", std::to_string(stats.total_samples), theme.accent);
      drawCard(image, cv::Rect(margin_x + 1 * (card_w + card_gap), card_y, card_w, card_h), theme, "Matched", std::to_string(stats.matched_samples), theme.success);
      drawCard(image, cv::Rect(margin_x + 2 * (card_w + card_gap), card_y, card_w, card_h), theme, "Mismatched", std::to_string(stats.mismatched_samples), theme.red);
      drawCard(image, cv::Rect(margin_x + 3 * (card_w + card_gap), card_y, card_w, card_h), theme, "Success rate", formatDouble(stats.success_rate, 2) + "%", theme.accent_alt);
      drawCard(image, cv::Rect(margin_x + 4 * (card_w + card_gap), card_y, card_w, card_h), theme, "Loop mean", formatDouble(stats.latency_stats.mean) + " us", theme.orange);
      drawCard(image, cv::Rect(margin_x + 5 * (card_w + card_gap), card_y, card_w, card_h), theme, "Loop stddev", formatDouble(stats.latency_stats.stddev) + " us", theme.purple);

      const int chart_y1 = 310;
      const int chart_y2 = 790;
      const int chart_h = 430;
      const int chart_gap = 20;
      const int chart_w = (width - 2 * margin_x - chart_gap) / 2;

      drawLineChart(
          image,
          cv::Rect(margin_x, chart_y1, chart_w, chart_h),
          theme,
          "Loop latency trend",
          "Matched samples only. Values are downsampled for rendering.",
          std::vector<ChartSeries>{{"Loop latency", "#c95f2d", stats.matched_latencies}});

      drawLineChart(
          image,
          cv::Rect(margin_x + chart_w + chart_gap, chart_y1, chart_w, chart_h),
          theme,
          "Bus update timing",
          "updateWrite, updateRead and update total cost per cycle.",
          std::vector<ChartSeries>{
              {"updateWrite", "#c95f2d", stats.write_values},
              {"updateRead", "#2d7dd2", stats.read_values},
              {"Update total", "#2e8b57", stats.update_total_values}});

      drawLineChart(
          image,
          cv::Rect(margin_x, chart_y2, chart_w, chart_h),
          theme,
          "Loop period and sequence delta",
          "Period stability and received_seq - expected_seq consistency.",
          std::vector<ChartSeries>{
              {"Loop period", "#8f3fb8", stats.period_values},
              {"Seq delta", "#b23a48", stats.sequence_deltas}});

      drawHistogramChart(
          image,
          cv::Rect(margin_x + chart_w + chart_gap, chart_y2, chart_w, chart_h),
          theme,
          "Loop latency histogram",
          "Distribution of matched loopback latency.",
          stats.matched_latencies,
          theme.orange);

      const int bottom_y = 1270;
      const int bottom_h = 420;
      const int stats_w = 1280;
      const int info_w = width - 2 * margin_x - stats_w - chart_gap;

      drawStatsTableImage(image, cv::Rect(margin_x, bottom_y, stats_w, bottom_h), theme, stats);
      drawInfoPanel(image, cv::Rect(margin_x + stats_w + chart_gap, bottom_y, info_w, bottom_h), theme, config, stats);

      if (!cv::imwrite(path, image))
      {
        throw std::runtime_error("Failed to write image report: " + path);
      }
    }

    std::string renderStatsRow(const std::string &label, const NumericStats &stats)
    {
      std::ostringstream html;
      html << "<tr>";
      html << "<th>" << escapeHtml(label) << "</th>";
      html << "<td>" << stats.count << "</td>";
      html << "<td>" << formatDouble(stats.min) << "</td>";
      html << "<td>" << formatDouble(stats.max) << "</td>";
      html << "<td>" << formatDouble(stats.mean) << "</td>";
      html << "<td>" << formatDouble(stats.variance) << "</td>";
      html << "<td>" << formatDouble(stats.stddev) << "</td>";
      html << "<td>" << formatDouble(stats.p50) << "</td>";
      html << "<td>" << formatDouble(stats.p90) << "</td>";
      html << "<td>" << formatDouble(stats.p95) << "</td>";
      html << "<td>" << formatDouble(stats.p99) << "</td>";
      html << "</tr>";
      return html.str();
    }

    std::string renderStatsTable(const ReportStats &stats)
    {
      std::ostringstream html;
      html << "<section><h2>统计指标</h2>";
      html << "<table><thead><tr>"
           << "<th>指标</th><th>样本数</th><th>最小值</th><th>最大值</th><th>均值</th>"
           << "<th>样本方差</th><th>标准差</th><th>P50</th><th>P90</th><th>P95</th><th>P99</th>"
           << "</tr></thead><tbody>";
      html << renderStatsRow("Loop 延迟 (us, 仅匹配样本)", stats.latency_stats);
      html << renderStatsRow("updateWrite (us)", stats.write_stats);
      html << renderStatsRow("updateRead (us)", stats.read_stats);
      html << renderStatsRow("总线一次更新总耗时 (us)", stats.update_total_stats);
      html << renderStatsRow("循环周期 (us)", stats.period_stats);
      html << "</tbody></table></section>";
      return html.str();
    }

    std::string renderSummaryCards(const LoopTestRunConfig &config, const ReportStats &stats)
    {
      std::ostringstream html;
      html << "<section><h2>运行摘要</h2><div class=\"summary-grid\">";
      html << "<div class=\"card\"><span class=\"card-title\">总样本</span><span class=\"card-value\">" << stats.total_samples << "</span></div>";
      html << "<div class=\"card\"><span class=\"card-title\">匹配样本</span><span class=\"card-value\">" << stats.matched_samples << "</span></div>";
      html << "<div class=\"card\"><span class=\"card-title\">失配样本</span><span class=\"card-value\">" << stats.mismatched_samples << "</span></div>";
      html << "<div class=\"card\"><span class=\"card-title\">成功率</span><span class=\"card-value\">" << formatDouble(stats.success_rate, 2) << "%</span></div>";
      html << "<div class=\"card\"><span class=\"card-title\">配置测量时长</span><span class=\"card-value\">" << formatDouble(config.measurement_duration_sec, 2) << " s</span></div>";
      html << "<div class=\"card\"><span class=\"card-title\">实际测量时长</span><span class=\"card-value\">" << formatDouble(config.actual_measurement_duration_sec, 3) << " s</span></div>";
      html << "<div class=\"card\"><span class=\"card-title\">Loop 均值</span><span class=\"card-value\">" << formatDouble(stats.latency_stats.mean) << " us</span></div>";
      html << "<div class=\"card\"><span class=\"card-title\">Loop 标准差</span><span class=\"card-value\">" << formatDouble(stats.latency_stats.stddev) << " us</span></div>";
      html << "</div></section>";
      return html.str();
    }

    std::string renderConfigTable(const LoopTestRunConfig &config)
    {
      std::ostringstream html;
      html << "<section><h2>测量参数</h2><table><tbody>";
      html << "<tr><th>Run ID</th><td>" << escapeHtml(config.run_id) << "</td></tr>";
      html << "<tr><th>Bus</th><td>" << escapeHtml(config.bus_name) << "</td></tr>";
      html << "<tr><th>Slave</th><td>" << escapeHtml(config.slave_name) << "</td></tr>";
      html << "<tr><th>Slave Address</th><td>" << config.slave_address << "</td></tr>";
      html << "<tr><th>Rate</th><td>" << formatDouble(config.rate_hz, 1) << " Hz</td></tr>";
      html << "<tr><th>Warmup Cycles</th><td>" << config.warmup_cycles << "</td></tr>";
      html << "<tr><th>Started At</th><td>" << escapeHtml(config.started_at) << "</td></tr>";
      html << "<tr><th>Finished At</th><td>" << escapeHtml(config.finished_at) << "</td></tr>";
      html << "<tr><th>Output Directory</th><td>" << escapeHtml(config.output_directory) << "</td></tr>";
      html << "</tbody></table></section>";
      return html.str();
    }

    std::string renderLegend(const std::vector<ChartSeries> &series)
    {
      std::ostringstream html;
      html << "<div class=\"legend\">";
      for (const ChartSeries &item : series)
      {
        html << "<span class=\"legend-item\"><span class=\"legend-dot\" style=\"background:" << item.color
             << ";\"></span>" << escapeHtml(item.name) << "</span>";
      }
      html << "</div>";
      return html.str();
    }

    std::string renderLineChart(const std::vector<ChartSeries> &series)
    {
      std::size_t max_points = 0;
      double min_value = std::numeric_limits<double>::max();
      double max_value = std::numeric_limits<double>::lowest();

      for (const ChartSeries &item : series)
      {
        max_points = std::max(max_points, item.values.size());
        for (const double value : item.values)
        {
          min_value = std::min(min_value, value);
          max_value = std::max(max_value, value);
        }
      }

      if (max_points == 0 || min_value == std::numeric_limits<double>::max())
      {
        return "<p class=\"empty\">当前没有可绘制的数据。</p>";
      }

      if (std::abs(max_value - min_value) < 1e-9)
      {
        min_value -= 1.0;
        max_value += 1.0;
      }

      const double width = 1080.0;
      const double height = 320.0;
      const double left_margin = 64.0;
      const double right_margin = 18.0;
      const double top_margin = 18.0;
      const double bottom_margin = 42.0;
      const double plot_width = width - left_margin - right_margin;
      const double plot_height = height - top_margin - bottom_margin;

      auto xForIndex = [left_margin, plot_width](const std::size_t index, const std::size_t total_points) {
        if (total_points <= 1)
        {
          return left_margin + plot_width / 2.0;
        }
        return left_margin + (static_cast<double>(index) / static_cast<double>(total_points - 1)) * plot_width;
      };

      auto yForValue = [top_margin, plot_height, min_value, max_value](const double value) {
        const double normalized = (value - min_value) / (max_value - min_value);
        return top_margin + plot_height - normalized * plot_height;
      };

      std::ostringstream svg;
      svg << "<svg viewBox=\"0 0 " << width << " " << height << "\" role=\"img\" aria-label=\"line chart\">";
      svg << "<rect x=\"0\" y=\"0\" width=\"" << width << "\" height=\"" << height << "\" fill=\"#fffdf8\" rx=\"16\"/>";

      for (int grid = 0; grid <= 4; ++grid)
      {
        const double ratio = static_cast<double>(grid) / 4.0;
        const double y = top_margin + plot_height * ratio;
        const double value = max_value - (max_value - min_value) * ratio;
        svg << "<line x1=\"" << left_margin << "\" y1=\"" << y << "\" x2=\"" << (left_margin + plot_width)
            << "\" y2=\"" << y << "\" stroke=\"#d9d1c0\" stroke-width=\"1\" stroke-dasharray=\"4 6\"/>";
        svg << "<text x=\"10\" y=\"" << (y + 4.0) << "\" fill=\"#6d6659\" font-size=\"12\">"
            << escapeHtml(formatDouble(value)) << "</text>";
      }

      svg << "<line x1=\"" << left_margin << "\" y1=\"" << top_margin << "\" x2=\"" << left_margin
          << "\" y2=\"" << (top_margin + plot_height) << "\" stroke=\"#8e8574\" stroke-width=\"1.2\"/>";
      svg << "<line x1=\"" << left_margin << "\" y1=\"" << (top_margin + plot_height) << "\" x2=\""
          << (left_margin + plot_width) << "\" y2=\"" << (top_margin + plot_height)
          << "\" stroke=\"#8e8574\" stroke-width=\"1.2\"/>";

      for (const ChartSeries &item : series)
      {
        if (item.values.empty())
        {
          continue;
        }

        if (item.values.size() == 1)
        {
          const double x = xForIndex(0, 1);
          const double y = yForValue(item.values.front());
          svg << "<circle cx=\"" << x << "\" cy=\"" << y << "\" r=\"3.5\" fill=\"" << item.color << "\"/>";
          continue;
        }

        svg << "<polyline fill=\"none\" stroke=\"" << item.color
            << "\" stroke-width=\"2.2\" stroke-linejoin=\"round\" stroke-linecap=\"round\" points=\"";
        for (std::size_t index = 0; index < item.values.size(); ++index)
        {
          svg << xForIndex(index, item.values.size()) << "," << yForValue(item.values[index]) << " ";
        }
        svg << "\"/>";
      }

      svg << "<text x=\"" << left_margin << "\" y=\"" << (height - 12.0)
          << "\" fill=\"#6d6659\" font-size=\"12\">0</text>";
      svg << "<text x=\"" << (left_margin + plot_width / 2.0 - 12.0) << "\" y=\"" << (height - 12.0)
          << "\" fill=\"#6d6659\" font-size=\"12\">" << (max_points / 2) << "</text>";
      svg << "<text x=\"" << (left_margin + plot_width - 34.0) << "\" y=\"" << (height - 12.0)
          << "\" fill=\"#6d6659\" font-size=\"12\">" << (max_points - 1) << "</text>";
      svg << "</svg>";
      return svg.str();
    }

    std::string renderHistogram(const std::vector<double> &values)
    {
      if (values.empty())
      {
        return "<p class=\"empty\">没有足够的匹配样本生成延迟分布图。</p>";
      }

      const double width = 1080.0;
      const double height = 320.0;
      const double left_margin = 64.0;
      const double right_margin = 18.0;
      const double top_margin = 18.0;
      const double bottom_margin = 42.0;
      const double plot_width = width - left_margin - right_margin;
      const double plot_height = height - top_margin - bottom_margin;

      const auto minmax = std::minmax_element(values.begin(), values.end());
      double min_value = *minmax.first;
      double max_value = *minmax.second;
      if (std::abs(max_value - min_value) < 1e-9)
      {
        max_value += 1.0;
      }

      const std::size_t bin_count = std::min<std::size_t>(30, std::max<std::size_t>(8, static_cast<std::size_t>(std::sqrt(values.size()))));
      std::vector<std::size_t> bins(bin_count, 0);
      for (const double value : values)
      {
        std::size_t index = static_cast<std::size_t>(
            ((value - min_value) / (max_value - min_value)) * static_cast<double>(bin_count - 1));
        index = std::min(index, bin_count - 1);
        ++bins[index];
      }

      const std::size_t max_bin = *std::max_element(bins.begin(), bins.end());
      std::ostringstream svg;
      svg << "<svg viewBox=\"0 0 " << width << " " << height << "\" role=\"img\" aria-label=\"histogram\">";
      svg << "<rect x=\"0\" y=\"0\" width=\"" << width << "\" height=\"" << height << "\" fill=\"#fffdf8\" rx=\"16\"/>";
      svg << "<line x1=\"" << left_margin << "\" y1=\"" << top_margin << "\" x2=\"" << left_margin
          << "\" y2=\"" << (top_margin + plot_height) << "\" stroke=\"#8e8574\" stroke-width=\"1.2\"/>";
      svg << "<line x1=\"" << left_margin << "\" y1=\"" << (top_margin + plot_height) << "\" x2=\""
          << (left_margin + plot_width) << "\" y2=\"" << (top_margin + plot_height)
          << "\" stroke=\"#8e8574\" stroke-width=\"1.2\"/>";

      const double bar_width = plot_width / static_cast<double>(bin_count);
      for (std::size_t index = 0; index < bin_count; ++index)
      {
        const double ratio = max_bin == 0 ? 0.0 : static_cast<double>(bins[index]) / static_cast<double>(max_bin);
        const double bar_height = ratio * plot_height;
        const double x = left_margin + static_cast<double>(index) * bar_width;
        const double y = top_margin + plot_height - bar_height;
        svg << "<rect x=\"" << (x + 1.0) << "\" y=\"" << y << "\" width=\"" << std::max(1.0, bar_width - 2.0)
            << "\" height=\"" << bar_height << "\" fill=\"#cf6a32\" opacity=\"0.88\"/>";
      }

      svg << "<text x=\"" << left_margin << "\" y=\"" << (height - 12.0)
          << "\" fill=\"#6d6659\" font-size=\"12\">" << escapeHtml(formatDouble(min_value)) << "</text>";
      svg << "<text x=\"" << (left_margin + plot_width - 52.0) << "\" y=\"" << (height - 12.0)
          << "\" fill=\"#6d6659\" font-size=\"12\">" << escapeHtml(formatDouble(max_value)) << "</text>";
      svg << "<text x=\"10\" y=\"" << (top_margin + 12.0) << "\" fill=\"#6d6659\" font-size=\"12\">" << max_bin << "</text>";
      svg << "</svg>";
      return svg.str();
    }

    std::string renderObservationTable(const std::vector<LoopbackObservation> &loop_samples,
                                       const std::size_t limit,
                                       const bool mismatches_only)
    {
      std::ostringstream html;
      html << "<table><thead><tr>"
           << "<th>Sample</th><th>Write Cycle</th><th>Read Cycle</th><th>Expected Seq</th><th>Received Seq</th>"
           << "<th>Expected Payload</th><th>Received Payload</th><th>Latency (us)</th><th>Matched</th><th>Reason</th>"
           << "</tr></thead><tbody>";

      std::size_t rendered = 0;
      for (const LoopbackObservation &sample : loop_samples)
      {
        if (mismatches_only && sample.matched)
        {
          continue;
        }
        if (rendered >= limit)
        {
          break;
        }

        html << "<tr>";
        html << "<td>" << sample.sample_index << "</td>";
        html << "<td>" << sample.write_cycle_index << "</td>";
        html << "<td>" << sample.read_cycle_index << "</td>";
        html << "<td>" << sample.expected_sequence << "</td>";
        html << "<td>" << sample.received_sequence << "</td>";
        html << "<td><code>" << escapeHtml(bytesToHex(sample.expected_data)) << "</code></td>";
        html << "<td><code>" << escapeHtml(bytesToHex(sample.received_data)) << "</code></td>";
        html << "<td>" << formatDouble(sample.loop_latency_us) << "</td>";
        html << "<td>" << (sample.matched ? "yes" : "no") << "</td>";
        html << "<td>" << escapeHtml(sample.mismatch_reason) << "</td>";
        html << "</tr>";
        ++rendered;
      }

      if (rendered == 0)
      {
        html << "<tr><td colspan=\"10\">没有符合条件的样本。</td></tr>";
      }

      html << "</tbody></table>";
      return html.str();
    }

    void writeLoopSamplesCsv(const std::string &path, const std::vector<LoopbackObservation> &loop_samples)
    {
      std::ofstream output(path);
      if (!output.is_open())
      {
        throw std::runtime_error("Failed to open loop sample csv: " + path);
      }

      output << "sample_index,write_cycle_index,read_cycle_index,expected_sequence,received_sequence,"
             << "expected_signature,received_signature,expected_command,received_command,"
             << "expected_frame_count,received_frame_count,expected_channel,received_channel,"
             << "expected_std_id,received_std_id,expected_reserved_hex,received_reserved_hex,"
             << "expected_data_hex,received_data_hex,loop_latency_us,matched,mismatch_reason\n";

      for (const LoopbackObservation &sample : loop_samples)
      {
        output << sample.sample_index << ','
               << sample.write_cycle_index << ','
               << sample.read_cycle_index << ','
               << sample.expected_sequence << ','
               << sample.received_sequence << ','
               << sample.expected_signature << ','
               << sample.received_signature << ','
               << static_cast<int>(sample.expected_command) << ','
               << static_cast<int>(sample.received_command) << ','
               << static_cast<int>(sample.expected_frame_count) << ','
               << static_cast<int>(sample.received_frame_count) << ','
               << static_cast<int>(sample.expected_channel) << ','
               << static_cast<int>(sample.received_channel) << ','
               << sample.expected_std_id << ','
               << sample.received_std_id << ','
               << quoteCsv(bytesToHex(sample.expected_reserved)) << ','
               << quoteCsv(bytesToHex(sample.received_reserved)) << ','
               << quoteCsv(bytesToHex(sample.expected_data)) << ','
               << quoteCsv(bytesToHex(sample.received_data)) << ','
               << formatDouble(sample.loop_latency_us, 6) << ','
               << (sample.matched ? 1 : 0) << ','
               << quoteCsv(sample.mismatch_reason) << '\n';
      }
    }

    void writeCycleTimingsCsv(const std::string &path, const std::vector<CycleTimingObservation> &cycle_timings)
    {
      std::ofstream output(path);
      if (!output.is_open())
      {
        throw std::runtime_error("Failed to open cycle timing csv: " + path);
      }

      output << "sample_index,cycle_index,write_us,read_us,update_total_us,loop_period_us\n";
      for (const CycleTimingObservation &sample : cycle_timings)
      {
        output << sample.sample_index << ','
               << sample.cycle_index << ','
               << formatDouble(sample.write_us, 6) << ','
               << formatDouble(sample.read_us, 6) << ','
               << formatDouble(sample.update_total_us, 6) << ','
               << formatDouble(sample.loop_period_us, 6) << '\n';
      }
    }

    void writeSummary(const std::string &path, const LoopTestRunConfig &config, const ReportStats &stats)
    {
      std::ofstream output(path);
      if (!output.is_open())
      {
        throw std::runtime_error("Failed to open summary file: " + path);
      }

      output << "Loop test report\n";
      output << "Run ID: " << config.run_id << "\n";
      output << "Started At: " << config.started_at << "\n";
      output << "Finished At: " << config.finished_at << "\n";
      output << "Bus: " << config.bus_name << "\n";
      output << "Slave: " << config.slave_name << " (" << config.slave_address << ")\n";
      output << "Rate: " << formatDouble(config.rate_hz, 1) << " Hz\n";
      output << "Warmup Cycles: " << config.warmup_cycles << "\n";
      output << "Configured Duration: " << formatDouble(config.measurement_duration_sec, 2) << " s\n";
      output << "Measured Duration: " << formatDouble(config.actual_measurement_duration_sec, 3) << " s\n\n";

      output << "Loopback samples: " << stats.total_samples << "\n";
      output << "Matched samples: " << stats.matched_samples << "\n";
      output << "Mismatched samples: " << stats.mismatched_samples << "\n";
      output << "Success rate: " << formatDouble(stats.success_rate, 2) << " %\n\n";

      auto writeStatsBlock = [&output](const std::string &label, const NumericStats &block) {
        output << label << "\n";
        output << "  count: " << block.count << "\n";
        output << "  min: " << formatDouble(block.min) << "\n";
        output << "  max: " << formatDouble(block.max) << "\n";
        output << "  mean: " << formatDouble(block.mean) << "\n";
        output << "  variance(sample): " << formatDouble(block.variance) << "\n";
        output << "  stddev: " << formatDouble(block.stddev) << "\n";
        output << "  p50: " << formatDouble(block.p50) << "\n";
        output << "  p90: " << formatDouble(block.p90) << "\n";
        output << "  p95: " << formatDouble(block.p95) << "\n";
        output << "  p99: " << formatDouble(block.p99) << "\n\n";
      };

      writeStatsBlock("Loop latency (matched only, us)", stats.latency_stats);
      writeStatsBlock("updateWrite (us)", stats.write_stats);
      writeStatsBlock("updateRead (us)", stats.read_stats);
      writeStatsBlock("Update total (us)", stats.update_total_stats);
      writeStatsBlock("Loop period (us)", stats.period_stats);
    }

    std::string buildHtmlReport(const LoopTestRunConfig &config,
                                const std::vector<LoopbackObservation> &loop_samples,
                                const ReportStats &stats)
    {
      const std::vector<ChartSeries> latency_series{
          {"Loop 延迟", "#c95f2d", stats.matched_latencies},
      };
      const std::vector<ChartSeries> update_timing_series{
          {"updateWrite", "#c95f2d", stats.write_values},
          {"updateRead", "#2d7dd2", stats.read_values},
          {"总耗时", "#2e8b57", stats.update_total_values},
      };
      const std::vector<ChartSeries> period_series{
          {"循环周期", "#8f3fb8", stats.period_values},
      };
      const std::vector<ChartSeries> delta_series{
          {"received_seq - expected_seq", "#b23a48", stats.sequence_deltas},
      };

      std::ostringstream html;
      html << "<!DOCTYPE html><html lang=\"zh-CN\"><head><meta charset=\"utf-8\"/>";
      html << "<title>Loop Test Report</title>";
      html << "<style>"
           << "body{margin:0;font-family:\"Noto Sans SC\",\"Source Han Sans SC\",sans-serif;background:#f5f1e8;color:#1e1b16;}"
           << "main{max-width:1200px;margin:0 auto;padding:40px 28px 64px;}"
           << "h1{margin:0 0 8px;font-size:34px;letter-spacing:0.04em;}"
           << "h2{margin:32px 0 14px;font-size:22px;}"
           << "p.lead{margin:0;color:#5f5648;}"
           << "section{margin-top:24px;}"
           << "table{width:100%;border-collapse:collapse;background:#fffdf8;border-radius:16px;overflow:hidden;box-shadow:0 10px 30px rgba(72,55,29,0.08);}"
           << "th,td{padding:12px 14px;border-bottom:1px solid #ebe2d2;text-align:left;vertical-align:top;font-size:14px;}"
           << "th{background:#f2eadb;font-weight:700;}"
           << "tr:last-child td{border-bottom:none;}"
           << ".summary-grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(180px,1fr));gap:14px;}"
           << ".card{background:linear-gradient(135deg,#fffaf0,#f3e7cf);border:1px solid #eadbbf;border-radius:18px;padding:18px;box-shadow:0 12px 26px rgba(82,58,17,0.08);}"
           << ".card-title{display:block;color:#6d6659;font-size:13px;margin-bottom:8px;}"
           << ".card-value{display:block;font-size:24px;font-weight:700;}"
           << ".chart-block{background:#fffdf8;border-radius:20px;padding:18px 18px 10px;margin-top:16px;box-shadow:0 12px 30px rgba(72,55,29,0.08);}"
           << ".legend{display:flex;flex-wrap:wrap;gap:12px;margin:0 0 12px;}"
           << ".legend-item{display:inline-flex;align-items:center;gap:8px;font-size:14px;color:#4b4336;}"
           << ".legend-dot{width:12px;height:12px;border-radius:999px;display:inline-block;}"
           << "code{font-family:\"Fira Code\",\"JetBrains Mono\",monospace;font-size:13px;}"
           << ".empty{padding:18px;background:#fffdf8;border-radius:16px;color:#6d6659;}"
           << "@media (max-width:768px){main{padding:24px 14px 48px;}h1{font-size:28px;}th,td{padding:10px 10px;font-size:12px;}}"
           << "</style></head><body><main>";
      html << "<h1>EtherCAT Loop Test 报告</h1>";
      html << "<p class=\"lead\">主站发送固定带序号 payload，检查从站是否在下一循环原样回环，并统计一拍回环延迟与总线更新耗时。</p>";
      html << renderSummaryCards(config, stats);
      html << renderConfigTable(config);
      html << renderStatsTable(stats);

      html << "<section><h2>图表</h2>";
      html << "<div class=\"chart-block\"><h3>Loop 延迟趋势</h3>" << renderLegend(latency_series) << renderLineChart(latency_series) << "</div>";
      html << "<div class=\"chart-block\"><h3>一次总线更新耗时</h3>" << renderLegend(update_timing_series) << renderLineChart(update_timing_series) << "</div>";
      html << "<div class=\"chart-block\"><h3>循环周期</h3>" << renderLegend(period_series) << renderLineChart(period_series) << "</div>";
      html << "<div class=\"chart-block\"><h3>序号偏差</h3>" << renderLegend(delta_series) << renderLineChart(delta_series) << "</div>";
      html << "<div class=\"chart-block\"><h3>Loop 延迟分布</h3>" << renderHistogram(stats.matched_latencies) << "</div>";
      html << "</section>";

      html << "<section><h2>样本预览</h2>";
      html << renderObservationTable(loop_samples, 20, false);
      html << "</section>";

      html << "<section><h2>失配样本</h2>";
      html << renderObservationTable(loop_samples, 50, true);
      html << "</section>";
      html << "</main></body></html>";
      return html.str();
    }
  } // namespace

  LoopTestArtifacts writeLoopTestArtifacts(const LoopTestRunConfig &config,
                                           const std::vector<LoopbackObservation> &loop_samples,
                                           const std::vector<CycleTimingObservation> &cycle_timings)
  {
    const std::string base_directory = config.output_directory.empty() ? "loop_test_results" : config.output_directory;
    const std::string report_directory = joinPath(base_directory, "run_" + config.run_id);

    if (!ensureDirectory(base_directory) || !ensureDirectory(report_directory))
    {
      throw std::runtime_error("Failed to create report directory: " + report_directory);
    }

    const ReportStats stats = buildReportStats(loop_samples, cycle_timings);

    LoopTestArtifacts artifacts;
    artifacts.report_directory = report_directory;
    artifacts.loop_samples_csv_path = joinPath(report_directory, "loopback_samples.csv");
    artifacts.cycle_timings_csv_path = joinPath(report_directory, "cycle_timings.csv");
    artifacts.summary_path = joinPath(report_directory, "summary.txt");
    artifacts.html_report_path = joinPath(report_directory, "report.html");
    artifacts.image_report_path = joinPath(report_directory, "report.png");

    writeLoopSamplesCsv(artifacts.loop_samples_csv_path, loop_samples);
    writeCycleTimingsCsv(artifacts.cycle_timings_csv_path, cycle_timings);
    writeSummary(artifacts.summary_path, config, stats);
    writeImageReport(artifacts.image_report_path, config, stats);

    std::ofstream html_output(artifacts.html_report_path);
    if (!html_output.is_open())
    {
      throw std::runtime_error("Failed to open html report: " + artifacts.html_report_path);
    }
    html_output << buildHtmlReport(config, loop_samples, stats);

    return artifacts;
  }

} // namespace soem_interface_examples
