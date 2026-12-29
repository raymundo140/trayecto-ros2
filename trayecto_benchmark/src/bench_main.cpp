// Copyright (c) 2026 Roberto Raymundo Gomez Vargas. MIT License.
//
// trayecto_bench — runs methods on simulated scenarios and writes one CSV row per
// metric. External methods can be compared on exactly the same scans:
//
//   trayecto_bench run   --scenario stop:10 --method ours --seeds 10 --csv out.csv
//   trayecto_bench dump  --scenario stop:10 --seed 1 --out scans.bin
//   (the external method reads scans.bin and writes its output file)
//   trayecto_bench score --scenario stop:10 --seed 1 --method name --in output.bin
//
// The file formats are described in docs/EXPERIMENTS.md.
#include <cstdint>
#include <cstring>
#include <fstream>
#include <iostream>
#include <map>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "trayecto/filter.hpp"
#include "trayecto_benchmark/evaluator.hpp"
#include "trayecto_benchmark/scenarios.hpp"

namespace
{

using trayecto::Config;
using trayecto_benchmark::Evaluator;
using trayecto_benchmark::MethodOutput;
using trayecto_benchmark::Scenario;
using trayecto_benchmark::SimulatedScan;

const std::vector<std::string> kMethods{
  "raw", "ours", "ours_30", "fixed_5", "fixed_30", "fixed_60", "no_memory", "no_release",
  "no_guard",
  "no_split", "no_life"};

Config configFor(const std::string & method)
{
  Config c;
  if (method == "ours") {
    // the defaults
  } else if (method.rfind("ours_", 0) == 0) {  // another full_proof_s, e.g. ours_30
    c.full_proof_s = std::stod(method.substr(5));
  } else if (method.rfind("fixed_", 0) == 0) {
    c.release_policy = trayecto::ReleasePolicy::kFixed;
    c.full_proof_s = std::stod(method.substr(6));
    c.arrival_proof_s = c.full_proof_s;
  } else if (method == "no_memory") {
    c.motion_memory_enabled = false;
  } else if (method == "no_release") {
    c.release_policy = trayecto::ReleasePolicy::kFixed;
    c.arrival_proof_s = c.full_proof_s;
  } else if (method == "no_guard") {
    c.pose_guard_enabled = false;
  } else if (method == "no_split") {
    c.identity_split_enabled = false;
  } else if (method == "no_life") {
    c.micro_motion_m = 1e3;
  } else {
    throw std::invalid_argument("unknown method: " + method);
  }
  return c;
}

void setField(Config & c, const std::string & assignment)
{
  const auto eq = assignment.find('=');
  const std::string key = assignment.substr(0, eq);
  const double value = std::stod(assignment.substr(eq + 1));
  const std::map<std::string, double *> fields{
    {"full_proof_s", &c.full_proof_s}, {"arrival_proof_s", &c.arrival_proof_s},
    {"free_margin_m", &c.free_margin_m}, {"resolution_m", &c.resolution_m},
    {"free_confirm_s", &c.free_confirm_s}, {"free_horizon_s", &c.free_horizon_s},
    {"structure_admit_s", &c.structure_admit_s}, {"compact_admit_s", &c.compact_admit_s},
    {"stray_admit_s", &c.stray_admit_s}, {"leg_gap_m", &c.leg_gap_m},
    {"association_gate_m", &c.association_gate_m},
    {"measurement_noise_m", &c.measurement_noise_m}, {"acceleration_mps2", &c.acceleration_mps2},
    {"moving_speed_mps", &c.moving_speed_mps}, {"paused_speed_mps", &c.paused_speed_mps},
    {"pause_confirm_s", &c.pause_confirm_s}, {"micro_motion_m", &c.micro_motion_m},
    {"max_object_size_m", &c.max_object_size_m}, {"max_range_m", &c.max_range_m},
    {"occlusion_memory_s", &c.occlusion_memory_s}, {"max_proof_s", &c.max_proof_s}};
  const auto it = fields.find(key);
  if (it == fields.end()) {throw std::invalid_argument("cannot set " + key);}
  *it->second = value;
}

struct Options
{
  std::string command;
  std::vector<std::string> scenarios;
  std::vector<std::string> methods;
  std::vector<std::string> settings;
  int seeds{1};
  int first_seed{1};
  std::string csv, in, out;
  trayecto_benchmark::LidarModel lidar;
  bool verbose{false};
  bool events{false};
};

Options parse(int argc, char ** argv)
{
  Options o;
  if (argc < 2) {throw std::invalid_argument("missing command");}
  o.command = argv[1];
  auto split = [](const std::string & text) {
    std::vector<std::string> parts;
    std::stringstream stream(text);
    for (std::string part; std::getline(stream, part, ','); ) {
      parts.push_back(part);
    }
    return parts;
  };
  for (int i = 2; i < argc; ++i) {
    const std::string key = argv[i];
    if (key == "--verbose") {
      o.verbose = true;
      continue;
    }
    if (key == "--events") {
      o.events = true;
      continue;
    }
    if (i + 1 >= argc) {throw std::invalid_argument("missing value for " + key);}
    const std::string value = argv[++i];
    if (key == "--scenario") {
      o.scenarios = split(value);
    } else if (key == "--method") {
      o.methods = split(value);
    } else if (key == "--set") {
      o.settings = split(value);
    } else if (key == "--seeds") {
      o.seeds = std::stoi(value);
    } else if (key == "--seed") {
      o.first_seed = std::stoi(value);
    } else if (key == "--rays") {
      o.lidar.rays = std::stoi(value);
    } else if (key == "--noise") {
      o.lidar.noise_std_m = std::stod(value);
    } else if (key == "--csv") {
      o.csv = value;
    } else if (key == "--in") {
      o.in = value;
    } else if (key == "--out") {
      o.out = value;
    } else {
      throw std::invalid_argument("unknown option " + key);
    }
  }
  if (o.scenarios.empty()) {throw std::invalid_argument("--scenario is required");}
  return o;
}

void write(
  std::ostream & csv, const std::string & scenario, const std::string & method, int seed,
  const std::map<std::string, double> & metrics)
{
  for (const auto & [name, value] : metrics) {
    csv << scenario << ',' << method << ',' << seed << ',' << name << ',' << value << '\n';
  }
}

template<typename T>
void put(std::ostream & s, const T & v) {s.write(reinterpret_cast<const char *>(&v), sizeof(T));}
template<typename T>
T get(std::istream & s)
{
  T v{};
  s.read(reinterpret_cast<char *>(&v), sizeof(T));
  if (!s) {throw std::runtime_error("the input file is too short");}
  return v;
}

// Tracks are reported in the frame of the input pose. Move them to the true
// frame, so that errors of the input pose are not charged to the tracker.
void toTrueFrame(const SimulatedScan & scan, MethodOutput & out)
{
  if (!scan.pose) {return;}
  const trayecto::Pose2 fix = trayecto::compose(scan.true_pose, scan.pose->inverse());
  for (auto & t : out.tracks) {
    t.position = fix.apply(t.position);
    t.velocity = fix.rotate(t.velocity);
  }
}

int run(const Options & o)
{
  std::ofstream file;
  if (!o.csv.empty()) {
    const bool is_new = !std::ifstream(o.csv).good();
    file.open(o.csv, std::ios::app);
    if (is_new) {file << "scenario,method,seed,metric,value\n";}
  }
  std::ostream & csv = o.csv.empty() ? std::cout : file;
  for (const auto & name : o.scenarios) {
    for (const auto & method : o.methods.empty() ? kMethods : o.methods) {
      for (int seed = o.first_seed; seed < o.first_seed + o.seeds; ++seed) {
        Scenario scenario = trayecto_benchmark::makeScenario(name, seed, o.lidar);
        auto & sim = scenario.simulator;
        std::optional<trayecto::Filter> filter;
        if (method != "raw") {
          Config config = configFor(method);
          for (const auto & s : o.settings) {
            setField(config, s);
          }
          filter.emplace(config);
        }
        Evaluator evaluator(scenario.warmup_s);
        if (o.events) {evaluator.logEvents(&std::cerr);}
        double time = 0.0;
        trayecto::FilterStats stats;
        while (time < scenario.duration_s) {
          const SimulatedScan scan = sim.next();
          time = scan.stamp;
          MethodOutput out;
          if (filter) {
            trayecto::ScanView view;
            view.stamp = scan.stamp;
            view.angle_min = sim.angleMin();
            view.angle_increment = sim.angleIncrement();
            view.range_min = sim.lidar().range_min;
            view.range_max = sim.lidar().range_max;
            view.ranges = scan.ranges.data();
            view.size = scan.ranges.size();
            const auto & result = filter->process(view, scan.pose);
            out.labels = result.labels;
            out.tracks = result.tracks;
            out.time_ms = result.stats.time_ms;
            stats = result.stats;
            if (o.verbose) {
              std::cerr << "t=" << scan.stamp << " guard=" << static_cast<int>(stats.guard)
                        << " shift=" << stats.guard_shift_m;
              for (const auto & a : sim.actors()) {
                int rays = 0;
                std::map<int, int> labels;
                for (std::size_t i = 0; i < scan.source.size(); ++i) {
                  if (scan.source[i] != a.id()) {continue;}
                  ++rays;
                  ++labels[static_cast<int>(out.labels[i])];
                }
                std::cerr << " | A" << a.id() << (a.state().moving ? "m" : "p") << " ("
                          << a.state().position.x << "," << a.state().position.y << ") n=" << rays;
                for (const auto & [l, c] : labels) {
                  std::cerr << " L" << l << ":" << c;
                }
              }
              for (const auto & t : out.tracks) {
                std::cerr << " | T" << t.id << " s" << static_cast<int>(t.state)
                          << (t.occluded ? "o" : "") << " (" << t.position.x << "," << t.position.y
                          << ") v=" << trayecto::norm(t.velocity) << " B=" << t.proof_required;
              }
              std::cerr << '\n';
            }
            toTrueFrame(scan, out);
          } else {
            out.labels.resize(scan.ranges.size());
            for (std::size_t i = 0; i < out.labels.size(); ++i) {
              out.labels[i] =
                scan.source[i] >= 0 ? trayecto::Label::kStatic : trayecto::Label::kNone;
            }
          }
          evaluator.add(scan, sim.actors(), out);
        }
        auto metrics = evaluator.results();
        if (filter) {
          metrics["guard_corrections"] = stats.guard_corrections;
          metrics["memory_resets"] = stats.memory_resets;
        } else {
          for (const char * key : {"time_mean_ms", "time_p99_ms", "time_max_ms", "mota_pct",
              "idf1_pct", "id_switches", "identity_kept_pct"})
          {
            metrics.erase(key);
          }
        }
        write(csv, name, method, seed, metrics);
      }
    }
  }
  return 0;
}

int dump(const Options & o)
{
  Scenario scenario = trayecto_benchmark::makeScenario(
    o.scenarios.front(), static_cast<std::uint32_t>(o.first_seed), o.lidar);
  auto & sim = scenario.simulator;
  std::vector<SimulatedScan> scans;
  for (double time = 0.0; time < scenario.duration_s; time = scans.back().stamp) {
    scans.push_back(sim.next());
  }
  std::ofstream out(o.out, std::ios::binary);
  put(out, static_cast<std::int32_t>(scans.size()));
  put(out, static_cast<std::int32_t>(sim.lidar().rays));
  put(out, sim.angleMin());
  put(out, sim.angleIncrement());
  put(out, sim.lidar().range_min);
  put(out, sim.lidar().range_max);
  for (const auto & s : scans) {
    const trayecto::Pose2 pose = s.pose.value_or(trayecto::Pose2{});
    put(out, s.stamp);
    put(out, s.pose ? 1.0 : 0.0);
    put(out, pose.x);
    put(out, pose.y);
    put(out, pose.yaw);
    out.write(
      reinterpret_cast<const char *>(s.ranges.data()),
      static_cast<std::streamsize>(s.ranges.size() * sizeof(float)));
  }
  return out ? 0 : 1;
}

int score(const Options & o)
{
  Scenario scenario = trayecto_benchmark::makeScenario(
    o.scenarios.front(), static_cast<std::uint32_t>(o.first_seed), o.lidar);
  auto & sim = scenario.simulator;
  std::ifstream in(o.in, std::ios::binary);
  if (!in) {throw std::runtime_error("cannot open " + o.in);}
  Evaluator evaluator(scenario.warmup_s);
  double time = 0.0;
  while (time < scenario.duration_s) {
    const SimulatedScan scan = sim.next();
    time = scan.stamp;
    MethodOutput out;
    out.time_ms = get<double>(in);
    for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
      out.labels.push_back(static_cast<trayecto::Label>(get<std::uint8_t>(in)));
    }
    const auto tracks = get<std::int32_t>(in);
    for (std::int32_t k = 0; k < tracks; ++k) {
      trayecto::TrackReport t;
      t.id = static_cast<std::uint32_t>(get<std::int32_t>(in));
      t.state = static_cast<trayecto::TrackState>(get<std::int32_t>(in));
      t.occluded = get<std::int32_t>(in) != 0;
      t.position.x = get<double>(in);
      t.position.y = get<double>(in);
      t.velocity.x = get<double>(in);
      t.velocity.y = get<double>(in);
      out.tracks.push_back(t);
    }
    toTrueFrame(scan, out);
    evaluator.add(scan, sim.actors(), out);
  }
  std::ofstream file;
  if (!o.csv.empty()) {
    const bool is_new = !std::ifstream(o.csv).good();
    file.open(o.csv, std::ios::app);
    if (is_new) {file << "scenario,method,seed,metric,value\n";}
  }
  write(
    o.csv.empty() ? std::cout : file, o.scenarios.front(),
    o.methods.empty() ? "external" : o.methods.front(), o.first_seed, evaluator.results());
  return 0;
}

void usage()
{
  std::cerr << "usage: trayecto_bench run|dump|score --scenario NAME[,NAME...]\n"
    "                    [--method M[,M...]]\n"
    "                    [--seeds N] [--seed FIRST] [--csv FILE] [--in FILE] [--out FILE]\n"
    "                    [--rays N] [--noise METERS] [--set field=value[,...]] [--events]\n"
    "                    [--verbose]\nmethods:";
  for (const auto & m : kMethods) {
    std::cerr << ' ' << m;
  }
  std::cerr << "\nscenarios:";
  for (const auto & s : trayecto_benchmark::scenarioNames()) {
    std::cerr << ' ' << s;
  }
  std::cerr << '\n';
}

}  // namespace

int main(int argc, char ** argv)
{
  try {
    const Options options = parse(argc, argv);
    if (options.command == "run") {return run(options);}
    if (options.command == "dump") {return dump(options);}
    if (options.command == "score") {return score(options);}
    throw std::invalid_argument("unknown command " + options.command);
  } catch (const std::exception & e) {
    std::cerr << "error: " << e.what() << '\n';
    usage();
    return 2;
  }
}
