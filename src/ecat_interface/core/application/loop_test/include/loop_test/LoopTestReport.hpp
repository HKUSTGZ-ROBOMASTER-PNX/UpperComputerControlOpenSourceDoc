#pragma once

#include "loop_test/ExampleSlave.hpp"

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace soem_interface_examples
{

  struct CycleTimingObservation
  {
    std::size_t sample_index = 0;
    std::size_t cycle_index = 0;
    double write_us = 0.0;
    double read_us = 0.0;
    double update_total_us = 0.0;
    double loop_period_us = 0.0;
  };

  struct LoopTestRunConfig
  {
    std::string run_id;
    std::string bus_name;
    std::string slave_name;
    uint32_t slave_address = 1;
    double rate_hz = 0.0;
    double measurement_duration_sec = 0.0;
    double actual_measurement_duration_sec = 0.0;
    std::size_t warmup_cycles = 0;
    std::string output_directory;
    std::string started_at;
    std::string finished_at;
  };

  struct LoopTestArtifacts
  {
    std::string report_directory;
    std::string loop_samples_csv_path;
    std::string cycle_timings_csv_path;
    std::string summary_path;
    std::string html_report_path;
    std::string image_report_path;
  };

  LoopTestArtifacts writeLoopTestArtifacts(const LoopTestRunConfig &config,
                                           const std::vector<LoopbackObservation> &loop_samples,
                                           const std::vector<CycleTimingObservation> &cycle_timings);

} // namespace soem_interface_examples
