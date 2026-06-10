/*
** Copyright (2019-2020) Robotics Systems Lab - ETH Zurich:
** Markus Staeuble, Jonas Junger, Johannes Pankert, Philipp Leemann,
** Tom Lankhorst, Samuel Bachmann, Gabriel Hottiger, Lennert Nachtigall,
** Mario Mauerer, Remo Diethelm
**
** This file is part of the soem_interface_rsl.
**
** The soem_interface_rsl is free software: you can redistribute it and/or modify
** it under the terms of the GNU General Public License as published by
** the Free Software Foundation, either version 3 of the License, or
** (at your option) any later version.
**
** The seom_interface is distributed in the hope that it will be useful,
** but WITHOUT ANY WARRANTY; without even the implied warranty of
** MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
** GNU General Public License for more details.
**
** You should have received a copy of the GNU General Public License
** along with the soem_interface_rsl.  If not, see <https://www.gnu.org/licenses/>.
*/

#include <loop_test/ExampleSlave.hpp>
#include <loop_test/LoopTestReport.hpp>
#include <soem_interface_rsl/EthercatBusBase.hpp>
#include <soem_rsl/soem_rsl/ethercattype.h>

#include <cerrno>
#include <chrono>
#include <csignal>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <sched.h>
#include <sstream>
#include <thread>
#include <unistd.h>

// This shows a minimal example on how to use the soem_interface_rsl library.
// Keep in mind that this is non-working example code, with only minimal error handling

std::atomic<bool> run_loop{true};

void signalHandler(int signum)
{
    std::cout << "Interrupt signal (" << signum << ") received.\n";
    run_loop.store(false);
}

namespace
{
struct RuntimeConfig
{
  std::string bus_name = "enp2s0";
  std::string slave_name = "ExampleSlave";
  uint32_t slave_address = 1;
  double rate_hz = 2000.0;
  double measurement_duration_sec = 10.0;
  std::size_t warmup_cycles = 100;
  std::string output_directory = "loop_test_results";
  double progress_log_interval_sec = 1.0;
};

RuntimeConfig loadConfig(const rclcpp::Node::SharedPtr &node)
{
  RuntimeConfig config;
  node->declare_parameter<std::string>("bus_name", config.bus_name);
  node->declare_parameter<std::string>("slave_name", config.slave_name);
  node->declare_parameter<int>("slave_address", static_cast<int>(config.slave_address));
  node->declare_parameter<double>("rate_hz", config.rate_hz);
  node->declare_parameter<double>("measurement_duration_sec", config.measurement_duration_sec);
  node->declare_parameter<int>("warmup_cycles", static_cast<int>(config.warmup_cycles));
  node->declare_parameter<std::string>("output_directory", config.output_directory);
  node->declare_parameter<double>("progress_log_interval_sec", config.progress_log_interval_sec);

  config.bus_name = node->get_parameter("bus_name").as_string();
  config.slave_name = node->get_parameter("slave_name").as_string();
  config.slave_address = static_cast<uint32_t>(node->get_parameter("slave_address").as_int());
  config.rate_hz = node->get_parameter("rate_hz").as_double();
  config.measurement_duration_sec = node->get_parameter("measurement_duration_sec").as_double();
  config.warmup_cycles = static_cast<std::size_t>(std::max<int64_t>(0, node->get_parameter("warmup_cycles").as_int()));
  config.output_directory = node->get_parameter("output_directory").as_string();
  config.progress_log_interval_sec = std::max(0.0, node->get_parameter("progress_log_interval_sec").as_double());
  return config;
}

std::string formatWallTime(const std::chrono::system_clock::time_point &time_point, const char *format)
{
  const std::time_t raw_time = std::chrono::system_clock::to_time_t(time_point);
  std::tm tm_value{};
  localtime_r(&raw_time, &tm_value);
  std::ostringstream stream;
  stream << std::put_time(&tm_value, format);
  return stream.str();
}
} // namespace

int main(int argc, char **argv)
{
  // 设置线程优先级
  pid_t pid = getpid(); // 获取当前进程 PID，也可以指定其他 PID
  struct sched_param param;
  param.sched_priority = 90; // 设置实时优先级为 50

  if (sched_setscheduler(pid, SCHED_FIFO, &param) == -1) {
    MELO_ERROR_STREAM("Failed to set real-time scheduler: " << strerror(errno));
    MELO_ERROR_STREAM("Need root privileges for real-time scheduling.");
  }

  signal(SIGINT, signalHandler);

  rclcpp::init(argc, argv);

  auto node = std::make_shared<rclcpp::Node>("loop_test_runner");
  const RuntimeConfig config = loadConfig(node);

  if (config.rate_hz <= 0.0)
  {
    RCLCPP_ERROR(node->get_logger(), "rate_hz must be positive.");
    rclcpp::shutdown();
    return 1;
  }

  std::unique_ptr<soem_interface_rsl::EthercatBusBase> bus =
      std::make_unique<soem_interface_rsl::EthercatBusBase>(config.bus_name);

  std::shared_ptr<soem_interface_examples::ExampleSlave> slave =
      std::make_shared<soem_interface_examples::ExampleSlave>(config.slave_name, bus.get(), config.slave_address);

  bus->addSlave(slave);
  if (!bus->startup(true))
  {
    RCLCPP_ERROR(node->get_logger(), "Failed to start EtherCAT bus on %s.", config.bus_name.c_str());
    rclcpp::shutdown();
    return 1;
  }
  bus->setState(EC_STATE_OPERATIONAL);

  if (!bus->waitForState(EC_STATE_OPERATIONAL, config.slave_address))
  {
    RCLCPP_ERROR(node->get_logger(), "Slave %u failed to reach OPERATIONAL state.", config.slave_address);
    bus->shutdown();
    rclcpp::shutdown();
    return 1;
  }

  RCLCPP_INFO(
      node->get_logger(),
      "Loop test config: bus=%s slave=%s address=%u rate=%.1fHz duration=%.3fs warmup=%zu output=%s",
      config.bus_name.c_str(),
      config.slave_name.c_str(),
      config.slave_address,
      config.rate_hz,
      config.measurement_duration_sec,
      config.warmup_cycles,
      config.output_directory.c_str());

  rclcpp::Rate rate(config.rate_hz);
  std::vector<soem_interface_examples::CycleTimingObservation> cycle_timings;

  if (config.measurement_duration_sec > 0.0)
  {
    const std::size_t reserve_count =
        static_cast<std::size_t>(config.measurement_duration_sec * config.rate_hz) + 16;
    cycle_timings.reserve(reserve_count);
  }

  std::size_t cycle_index = 0;
  bool measurement_started = false;
  std::chrono::steady_clock::time_point measurement_start_steady{};
  std::chrono::steady_clock::time_point measurement_finish_steady{};
  std::chrono::steady_clock::time_point previous_measurement_cycle_start{};
  bool have_previous_measurement_cycle = false;
  std::chrono::system_clock::time_point measurement_start_wall{};
  std::chrono::system_clock::time_point measurement_finish_wall{};
  std::chrono::steady_clock::time_point next_progress_log{};

  auto startMeasurement = [&]() {
    slave->resetMeasurements();
    slave->setMeasurementEnabled(true);
    cycle_timings.clear();
    measurement_started = true;
    measurement_start_steady = std::chrono::steady_clock::now();
    measurement_start_wall = std::chrono::system_clock::now();
    measurement_finish_steady = measurement_start_steady;
    measurement_finish_wall = measurement_start_wall;
    previous_measurement_cycle_start = std::chrono::steady_clock::time_point{};
    have_previous_measurement_cycle = false;

    if (config.progress_log_interval_sec > 0.0)
    {
      next_progress_log = measurement_start_steady +
                          std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                              std::chrono::duration<double>(config.progress_log_interval_sec));
    }

    RCLCPP_INFO(
        node->get_logger(),
        "Measurement started after %zu warmup cycles. Target duration: %.3f s.",
        config.warmup_cycles,
        config.measurement_duration_sec);
  };

  if (config.warmup_cycles == 0)
  {
    startMeasurement();
  }

  while (run_loop.load())
  {
    if (!bus->busIsAvailable() || !bus->busIsOk())
    {
      MELO_ERROR_STREAM("Bus error detected, stopping main loop.");
      break;
    }

    const auto start_time = std::chrono::steady_clock::now();
    bus->updateWrite();
    const auto update_time = std::chrono::steady_clock::now();
    bus->updateRead();
    const auto end_time = std::chrono::steady_clock::now();

    ++cycle_index;

    if (!measurement_started && cycle_index >= config.warmup_cycles)
    {
      startMeasurement();
    }
    else if (measurement_started)
    {
      soem_interface_examples::CycleTimingObservation timing;
      timing.sample_index = cycle_timings.size() + 1;
      timing.cycle_index = cycle_index;
      timing.write_us = std::chrono::duration<double, std::micro>(update_time - start_time).count();
      timing.read_us = std::chrono::duration<double, std::micro>(end_time - update_time).count();
      timing.update_total_us = std::chrono::duration<double, std::micro>(end_time - start_time).count();
      timing.loop_period_us = have_previous_measurement_cycle
                                  ? std::chrono::duration<double, std::micro>(start_time - previous_measurement_cycle_start).count()
                                  : timing.update_total_us;
      cycle_timings.push_back(timing);

      previous_measurement_cycle_start = start_time;
      have_previous_measurement_cycle = true;
      measurement_finish_steady = end_time;
      measurement_finish_wall = std::chrono::system_clock::now();

      if (config.progress_log_interval_sec > 0.0 && end_time >= next_progress_log)
      {
        RCLCPP_INFO(
            node->get_logger(),
            "Progress: measured_cycles=%zu loop_samples=%zu mismatches=%zu",
            cycle_timings.size(),
            slave->getObservedCount(),
            slave->getErrorCount());
        next_progress_log = end_time +
                            std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                                std::chrono::duration<double>(config.progress_log_interval_sec));
      }

      const double elapsed_sec = std::chrono::duration<double>(end_time - measurement_start_steady).count();
      if (config.measurement_duration_sec > 0.0 && elapsed_sec >= config.measurement_duration_sec)
      {
        RCLCPP_INFO(node->get_logger(), "Measurement duration reached: %.3f s.", elapsed_sec);
        break;
      }
    }

    if (!rate.sleep())
    {
      rate.reset();
      MELO_WARN_STREAM("Loop overrun!");
    }
  }

  slave->setMeasurementEnabled(false);
  if (measurement_started && measurement_finish_steady < measurement_start_steady)
  {
    measurement_finish_steady = std::chrono::steady_clock::now();
    measurement_finish_wall = std::chrono::system_clock::now();
  }

  const double actual_measurement_duration_sec =
      measurement_started ? std::chrono::duration<double>(measurement_finish_steady - measurement_start_steady).count() : 0.0;

  const auto &loop_samples = slave->getLoopbackObservations();
  const std::string run_id = formatWallTime(
      measurement_started ? measurement_start_wall : std::chrono::system_clock::now(),
      "%Y%m%d_%H%M%S");

  soem_interface_examples::LoopTestRunConfig report_config;
  report_config.run_id = run_id;
  report_config.bus_name = config.bus_name;
  report_config.slave_name = config.slave_name;
  report_config.slave_address = config.slave_address;
  report_config.rate_hz = config.rate_hz;
  report_config.measurement_duration_sec = config.measurement_duration_sec;
  report_config.actual_measurement_duration_sec = actual_measurement_duration_sec;
  report_config.warmup_cycles = config.warmup_cycles;
  report_config.output_directory = config.output_directory;
  report_config.started_at = formatWallTime(
      measurement_started ? measurement_start_wall : std::chrono::system_clock::now(),
      "%Y-%m-%d %H:%M:%S");
  report_config.finished_at = formatWallTime(
      measurement_started ? measurement_finish_wall : std::chrono::system_clock::now(),
      "%Y-%m-%d %H:%M:%S");

  try
  {
    const soem_interface_examples::LoopTestArtifacts artifacts =
        soem_interface_examples::writeLoopTestArtifacts(report_config, loop_samples, cycle_timings);

    RCLCPP_INFO(
        node->get_logger(),
        "Loop test report saved: image=%s report=%s summary=%s loop_csv=%s timing_csv=%s",
        artifacts.image_report_path.c_str(),
        artifacts.html_report_path.c_str(),
        artifacts.summary_path.c_str(),
        artifacts.loop_samples_csv_path.c_str(),
        artifacts.cycle_timings_csv_path.c_str());
    RCLCPP_INFO(
        node->get_logger(),
        "Loop test result: samples=%zu mismatches=%zu success_rate=%.2f%% actual_duration=%.3fs",
        loop_samples.size(),
        slave->getErrorCount(),
        loop_samples.empty() ? 0.0 : 100.0 * static_cast<double>(loop_samples.size() - slave->getErrorCount()) /
                                           static_cast<double>(loop_samples.size()),
        actual_measurement_duration_sec);
  }
  catch (const std::exception &exception)
  {
    RCLCPP_ERROR(node->get_logger(), "Failed to write loop test artifacts: %s", exception.what());
  }

  bus->shutdown();
  rclcpp::shutdown();
  return 0;
}
