// Runs the UWB plugin in-process in TWR mode on static setups: builds the
// entities Gazebo would create, calls the real Configure and PreUpdate at the
// preset's rate, and prints every published range. Documented in
// docs/validation.md (Reproducing the results: The replay harness).
//
// Written on 2026-11-18 for the dwm3000evb_twr replay and recovered from that
// session's record after its working copy was lost; since then: the optional
// bias_cm field (2026-12-18).
//
// Usage: harness_twr <preset_params.txt> <jobs.txt> <seconds>
//   jobs.txt lines: <setup file> <seed> <label>
//   setup lines:    anchor <id> x y z [bias_cm]  |  tag <id> x y z
//                   (bias_cm: the anchor's fixed offset, set on its link as
//                   <uwb:bias_cm>, as a world file would)
//                   Instead of x y z, "track <file>" moves the transceiver
//                   along a recorded path: lines "t x y z" (s, m),
//                   interpolated linearly at each update (held at the ends).
// Output: M <label> <anchor id> <t s> <true distance cm> <range cm>   (each published range)
//         D <label> <anchor id> <t s> <true distance cm>   (each update whose range was dropped)
//         N <label> <anchor id> <updates> <published>
#include "UWBGazeboSystem.hpp"
#include <gz/common/Console.hh>
#include <gz/msgs/double.pb.h>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/EventManager.hh>
#include <gz/sim/components/Link.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/sim/components/World.hh>
#include <gz/transport/Node.hh>
#include <sdf/Model.hh>
#include <sdf/Root.hh>
#include <sdf/World.hh>
#include <array>
#include <fstream>
#include <iostream>
#include <algorithm>
#include <map>
#include <mutex>
#include <sstream>
#include <thread>

using namespace gz;

// A recorded path: "t x y z" lines, linear interpolation, held at the ends.
struct Track
{
  std::vector<std::array<double, 4>> points;
  bool Load(const std::string &_path)
  {
    std::ifstream in(_path);
    double t, x, y, z;
    while (in >> t >> x >> y >> z) points.push_back({t, x, y, z});
    return !points.empty();
  }
  math::Vector3d At(double _t) const
  {
    if (_t <= points.front()[0]) return {points.front()[1], points.front()[2], points.front()[3]};
    if (_t >= points.back()[0]) return {points.back()[1], points.back()[2], points.back()[3]};
    auto hi = std::upper_bound(points.begin(), points.end(), _t,
                               [](double v, const std::array<double, 4> &p) { return v < p[0]; });
    const auto &b = *hi; const auto &a = *(hi - 1);
    const double f = (_t - a[0]) / (b[0] - a[0]);
    return {a[1] + f * (b[1] - a[1]), a[2] + f * (b[2] - a[2]), a[3] + f * (b[3] - a[3])};
  }
};

int main(int argc, char **argv)
{
  if (argc < 4) { std::cerr << "usage\n"; return 1; }
  common::Console::SetVerbosity(1);
  std::ifstream paramFile(argv[1]);
  std::stringstream params; params << paramFile.rdbuf();
  const double seconds = std::stod(argv[3]);

  std::mutex mtx;
  // Per anchor: (simulation-time stamp ns, value), in arrival order. The
  // plugin stamps every message with its update's simulation time; delivery
  // is asynchronous, so ranges are matched to updates by stamp.
  using Stamped = std::vector<std::pair<int64_t, double>>;
  std::map<int, Stamped> received;
  std::map<int, Stamped> truth;
  auto stampOf = [](const msgs::Double &_m)
  { return static_cast<int64_t>(_m.header().stamp().sec()) * 1000000000 + _m.header().stamp().nsec(); };
  transport::Node node;
  std::map<int, bool> subscribed;

  std::ifstream jobs(argv[2]);
  std::string setupPath, label;
  unsigned int seed;
  while (jobs >> setupPath >> seed >> label)
  {
    std::ifstream setup(setupPath);
    std::map<int, math::Vector3d> anchors;
    std::map<int, double> anchorBiasCm;
    std::map<int, Track> anchorTracks;
    math::Vector3d tag;
    Track tagTrack;
    std::string line;
    while (std::getline(setup, line))
    {
      std::istringstream fields(line);
      std::string key, first; int id; double x, y, z, bias;
      if (!(fields >> key >> id >> first)) continue;
      Track track;
      if (first == "track")
      {
        std::string path;
        if (!(fields >> path) || !track.Load(path)) { std::cerr << "bad track in " << setupPath << "\n"; return 1; }
        const auto start = track.At(0.0); x = start.X(); y = start.Y(); z = start.Z();
      }
      else
      {
        x = std::stod(first);
        if (!(fields >> y >> z)) continue;
      }
      if (key == "anchor")
      {
        anchors[id] = {x, y, z};
        if (!track.points.empty()) anchorTracks[id] = track;
        if (fields >> bias) anchorBiasCm[id] = bias;
      }
      else { tag = {x, y, z}; tagTrack = track; }
    }
    const bool moving = !tagTrack.points.empty() || !anchorTracks.empty();

    sim::EntityComponentManager ecm;
    const auto world = ecm.CreateEntity();
    ecm.CreateComponent(world, sim::components::World());
    ecm.CreateComponent(world, sim::components::Name("w"));
    auto addModelLink = [&](const std::string &_model, const std::string &_link, const math::Vector3d &_p)
    {
      const auto m = ecm.CreateEntity();
      ecm.CreateComponent(m, sim::components::Model());
      ecm.CreateComponent(m, sim::components::Name(_model));
      ecm.CreateComponent(m, sim::components::Pose(math::Pose3d(_p, math::Quaterniond::Identity)));
      ecm.CreateComponent(m, sim::components::ParentEntity(world));
      ecm.SetParentEntity(m, world);
      const auto l = ecm.CreateEntity();
      ecm.CreateComponent(l, sim::components::Link());
      ecm.CreateComponent(l, sim::components::Name(_link));
      ecm.CreateComponent(l, sim::components::Pose(math::Pose3d::Zero));
      ecm.CreateComponent(l, sim::components::ParentEntity(m));
      ecm.SetParentEntity(l, m);
      return m;
    };
    std::map<int, sim::Entity> anchorModels;
    for (const auto &[aid, p] : anchors)
    {
      const std::string model = "anchor" + std::to_string(aid);
      const std::string link = "uwb_anchor_" + std::to_string(aid);
      const auto m = addModelLink(model, link, p);
      anchorModels[aid] = m;
      const auto bias = anchorBiasCm.find(aid);
      if (bias == anchorBiasCm.end()) continue;
      // The plugin reads a fixed offset from the model's SDF, on the link:
      // the same element a world file would declare.
      std::ostringstream biasText; biasText.precision(17); biasText << bias->second;
      const std::string modelXml =
          "<?xml version='1.0'?><sdf version='1.9' xmlns:uwb='https://github.com/amartinezsilva/UWBPX4Sim'>"
          "<model name='" + model + "'><link name='" + link + "'>"
          "<uwb:bias_cm>" + biasText.str() + "</uwb:bias_cm></link></model></sdf>";
      sdf::Root modelRoot;
      const auto modelErrors = modelRoot.LoadSdfString(modelXml);
      if (!modelErrors.empty() || !modelRoot.Model())
      {
        std::cerr << "anchor " << aid << " bias: " << (modelErrors.empty() ? "no model" : modelErrors[0].Message()) << "\n";
        return 1;
      }
      ecm.CreateComponent(m, sim::components::ModelSdf(*modelRoot.Model()));
    }
    const auto tagModel = addModelLink("tag", "uwb_tag_0", tag);

    for (const auto &[aid, p] : anchors)
    {
      if (subscribed[aid]) continue;
      std::function<void(const msgs::Double &)> cb = [&, aid = aid](const msgs::Double &_m)
      { std::lock_guard<std::mutex> lock(mtx); received[aid].emplace_back(stampOf(_m), _m.data()); };
      node.Subscribe("/uwb_gz_simulator/distances/a" + std::to_string(aid) + "t0", cb);
      // The plugin publishes the true distance at every update, before deciding
      // whether the range is dropped: it marks the updates (moving setups).
      std::function<void(const msgs::Double &)> gcb = [&, aid = aid](const msgs::Double &_m)
      { std::lock_guard<std::mutex> lock(mtx); truth[aid].emplace_back(stampOf(_m), _m.data()); };
      node.Subscribe("/uwb_gz_simulator/distances_ground_truth/a" + std::to_string(aid) + "t0", gcb);
      subscribed[aid] = true;
    }

    const std::string xml = "<?xml version='1.0'?><sdf version='1.9'><world name='w'>"
                            "<plugin filename='x' name='custom::UWBGazeboSystem'>" + params.str() +
                            "<random_seed>" + std::to_string(seed) + "</random_seed>"
                            "</plugin></world></sdf>";
    sdf::Root root;
    const auto errors = root.LoadSdfString(xml);
    if (!errors.empty()) { std::cerr << errors[0].Message() << "\n"; return 1; }
    custom::UWBGazeboSystem system;
    sim::EventManager events;
    system.Configure(world, root.WorldByIndex(0)->Element()->GetElement("plugin"), ecm, events);

    { std::lock_guard<std::mutex> lock(mtx); received.clear(); truth.clear(); }
    // Rate from the preset is applied by the plugin; step at 1 ms and count
    // updates by the ground-truth-free route: every step the plugin decides.
    double rate = 10.0;
    {
      const auto p = params.str(); const auto i = p.find("<update_rate_hz>");
      if (i != std::string::npos) rate = std::stod(p.substr(i + 16));
    }
    const int updates = static_cast<int>(seconds * rate + 0.5);
    sim::UpdateInfo info; info.paused = false;
    const auto period = std::chrono::duration<double>(1.0 / rate);
    for (int k = 1; k <= updates; ++k)
    {
      info.simTime = std::chrono::duration_cast<std::chrono::steady_clock::duration>(period * k);
      info.iterations = k;
      if (!moving)
      {
        system.PreUpdate(info, ecm);
        continue;
      }
      // Move the tracked transceivers to where they are at this update.
      const double t = k / rate;
      if (!tagTrack.points.empty())
        ecm.Component<sim::components::Pose>(tagModel)->Data() = math::Pose3d(tagTrack.At(t), math::Quaterniond::Identity);
      for (const auto &[aid, track] : anchorTracks)
        ecm.Component<sim::components::Pose>(anchorModels[aid])->Data() = math::Pose3d(track.At(t), math::Quaterniond::Identity);
      system.PreUpdate(info, ecm);
    }
    // Wait until every update's true distance has arrived (one per anchor per
    // update), then a little longer for the last update's ranges.
    for (int waited = 0;; ++waited)
    {
      bool complete = true;
      {
        std::lock_guard<std::mutex> lock(mtx);
        for (const auto &[aid, p] : anchors)
          complete = complete && truth[aid].size() >= static_cast<std::size_t>(updates);
      }
      if (complete) break;
      if (waited > 5000)
      {
        std::cerr << label << ": not every update's true distance arrived within 5 s\n";
        return 1;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    std::lock_guard<std::mutex> lock(mtx);
    for (const auto &[aid, p] : anchors)
      {
        std::map<int64_t, double> truthAt(truth[aid].begin(), truth[aid].end());
        Stamped ranges = received[aid];
        std::sort(ranges.begin(), ranges.end());
        for (const auto &[stamp, value] : ranges)
          std::cout << "M " << label << " " << aid << " " << stamp * 1e-9 << " " << truthAt.at(stamp)
                    << " " << value << "\n";
        // Updates without a range: their true distance, so reception can be
        // counted against distance.
        std::map<int64_t, double> rangeAt(ranges.begin(), ranges.end());
        for (const auto &[stamp, gt] : truthAt)
          if (rangeAt.find(stamp) == rangeAt.end())
            std::cout << "D " << label << " " << aid << " " << stamp * 1e-9 << " " << gt << "\n";
      }
    for (const auto &[aid, p] : anchors)
      std::cout << "N " << label << " " << aid << " " << updates << " " << received[aid].size() << "\n";
  }
  return 0;
}
