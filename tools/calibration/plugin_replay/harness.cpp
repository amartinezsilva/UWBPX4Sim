// Runs the UWB plugin in-process: builds the entities Gazebo would create,
// calls the real Configure and PreUpdate at the preset's rate, and prints
// every published measurement (TWR ranges, or TDOA in uwb_mode tdoa).
// Documented in
// docs/validation.md (Reproducing the results: The replay harness).
//
// Written on 2026-11-18 for the dwm3000evb_twr replay and recovered from that
// session's record after its working copy was lost; since then: the optional
// bias_cm field (2026-12-18); tracks, timed output, TDOA mode and obstacles
// (2026-12-20); the room's field seed (2026-12-23); attitude in tracks and the
// tag's carrier (2026-12-24).
//
// Usage: harness <preset_params.txt> <jobs.txt> <seconds>
//   jobs.txt lines: <setup file> <seed> <label>
//   setup lines:    anchor <id> x y z [bias_cm]  |  tag <id> x y z
//                   (bias_cm: the anchor's fixed offset, set on its link as
//                   <uwb:bias_cm>, as a world file would)
//                   Instead of x y z, "track <file>" moves the transceiver
//                   along a recorded path: lines "t x y z" (s, m),
//                   interpolated linearly at each update (held at the ends).
//                   Lines "t x y z qx qy qz qw" add the attitude (body to
//                   world), interpolated by slerp; it turns the carrier.
//                   "carrier sx sy sz dx dy dz" mounts the tag on a vehicle
//                   body: a box of size s (m) centred at d from the tag, in
//                   the body frame, as the model's base_link (what the
//                   plugin's body shadow tests).
//                   "world <file.sdf>" adds the world file's models as
//                   obstacles (links, collisions and their poses).
//                   "field_seed <n>" sets the plugin's noise_field_seed
//                   (the room), so setups of one session share a field.
// Environment: HARNESS_VERBOSITY (default 1, errors only).
// Output: M <label> <anchor id> <t s> <true distance cm> <range cm>   (each published range)
//         D <label> <anchor id> <t s> <true distance cm>   (each update whose range was dropped)
//         N <label> <anchor id> <updates> <published>
// In uwb_mode tdoa the same lines describe anchor pairs, named a<A>a<B> in
// place of the anchor id and paired as the plugin pairs them (tdoa_pairing):
// "true distance" and "range" are the true and measured TDOA, d_B - d_A (cm).
#include "UWBGazeboSystem.hpp"
#include <gz/common/Console.hh>
#include <gz/msgs/double.pb.h>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/EventManager.hh>
#include <gz/sim/components/Collision.hh>
#include <gz/sim/components/Geometry.hh>
#include <gz/sim/components/Link.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/sim/components/World.hh>
#include <gz/transport/Node.hh>
#include <sdf/Box.hh>
#include <sdf/Collision.hh>
#include <sdf/Geometry.hh>
#include <sdf/Link.hh>
#include <sdf/Model.hh>
#include <sdf/Root.hh>
#include <sdf/World.hh>
#include <array>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <algorithm>
#include <map>
#include <mutex>
#include <optional>
#include <set>
#include <sstream>
#include <thread>

using namespace gz;

// A recorded path: "t x y z" lines, linear interpolation, held at the ends;
// optionally "t x y z qx qy qz qw" lines (every line or none), the attitude
// interpolated by slerp.
struct Track
{
  std::vector<std::array<double, 4>> points;
  std::vector<math::Quaterniond> rots;
  bool Load(const std::string &_path)
  {
    std::ifstream in(_path);
    std::string line;
    while (std::getline(in, line))
    {
      std::istringstream fields(line);
      std::vector<double> v; double value;
      while (fields >> value) v.push_back(value);
      if (v.empty()) continue;
      if (v.size() != 4 && v.size() != 8) return false;
      if (!points.empty() && (v.size() == 8) != !rots.empty()) return false;
      points.push_back({v[0], v[1], v[2], v[3]});
      if (v.size() == 8)
      {
        math::Quaterniond q(v[7], v[4], v[5], v[6]);
        q.Normalize();
        rots.push_back(q);
      }
    }
    return !points.empty();
  }
  math::Quaterniond Rot(double _t) const
  {
    if (rots.empty()) return math::Quaterniond::Identity;
    if (_t <= points.front()[0]) return rots.front();
    if (_t >= points.back()[0]) return rots.back();
    const auto hi = std::upper_bound(points.begin(), points.end(), _t,
                                     [](double v, const std::array<double, 4> &p) { return v < p[0]; });
    const std::size_t i = hi - points.begin();
    const double f = (_t - points[i - 1][0]) / (points[i][0] - points[i - 1][0]);
    return math::Quaterniond::Slerp(f, rots[i - 1], rots[i], true);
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
  // HARNESS_VERBOSITY=3 shows the plugin's messages (e.g. blocked lengths).
  const char *verbosity = std::getenv("HARNESS_VERBOSITY");
  common::Console::SetVerbosity(verbosity ? std::atoi(verbosity) : 1);
  std::ifstream paramFile(argv[1]);
  std::stringstream params; params << paramFile.rdbuf();
  const double seconds = std::stod(argv[3]);

  std::mutex mtx;
  // Per anchor: (simulation-time stamp ns, value), in arrival order. The
  // plugin stamps every message with its update's simulation time; delivery
  // is asynchronous, so ranges are matched to updates by stamp.
  using Stamped = std::vector<std::pair<int64_t, double>>;
  std::map<std::string, Stamped> received;
  std::map<std::string, Stamped> truth;
  auto stampOf = [](const msgs::Double &_m)
  { return static_cast<int64_t>(_m.header().stamp().sec()) * 1000000000 + _m.header().stamp().nsec(); };
  transport::Node node;
  std::set<std::string> subscribed;
  const bool tdoa = params.str().find("<uwb_mode>tdoa</uwb_mode>") != std::string::npos;
  const bool consecutive = params.str().find("<tdoa_pairing>consecutive</tdoa_pairing>") != std::string::npos;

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
    std::vector<std::string> worldFiles;
    std::string fieldSeed;
    std::optional<std::pair<math::Vector3d, math::Vector3d>> carrier;  // size, offset
    std::string line;
    while (std::getline(setup, line))
    {
      std::istringstream fields(line);
      if (line.rfind("carrier ", 0) == 0)
      {
        std::string key; double sx, sy, sz, dx, dy, dz;
        if (!(fields >> key >> sx >> sy >> sz >> dx >> dy >> dz) || sx <= 0.0 || sy <= 0.0 || sz <= 0.0)
        { std::cerr << "bad carrier in " << setupPath << "\n"; return 1; }
        carrier = std::make_pair(math::Vector3d(sx, sy, sz), math::Vector3d(dx, dy, dz));
        continue;
      }
      if (line.rfind("world ", 0) == 0)
      {
        std::string key, path; fields >> key >> path;
        worldFiles.push_back(path);
        continue;
      }
      if (line.rfind("field_seed ", 0) == 0)
      {
        std::string key; fields >> key >> fieldSeed;
        continue;
      }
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
    if (!tagTrack.points.empty())
      ecm.Component<sim::components::Pose>(tagModel)->Data().Rot() = tagTrack.Rot(0.0);
    // The tag's carrier: a base_link with one box collision on the tag's own
    // model, as a vehicle model carries it (the plugin finds vehicle bodies
    // as base_link on a model with a UWB link).
    if (carrier)
    {
      const auto l = ecm.CreateEntity();
      ecm.CreateComponent(l, sim::components::Link());
      ecm.CreateComponent(l, sim::components::Name("base_link"));
      ecm.CreateComponent(l, sim::components::Pose(math::Pose3d(carrier->second, math::Quaterniond::Identity)));
      ecm.CreateComponent(l, sim::components::ParentEntity(tagModel));
      ecm.SetParentEntity(l, tagModel);
      sdf::Box box; box.SetSize(carrier->first);
      sdf::Geometry geometry; geometry.SetType(sdf::GeometryType::BOX); geometry.SetBoxShape(box);
      sdf::Collision collision; collision.SetName("body"); collision.SetGeom(geometry);
      const auto c = ecm.CreateEntity();
      ecm.CreateComponent(c, sim::components::Collision());
      ecm.CreateComponent(c, sim::components::Name("body"));
      ecm.CreateComponent(c, sim::components::CollisionElement(collision));
      ecm.CreateComponent(c, sim::components::Geometry(geometry));
      ecm.CreateComponent(c, sim::components::Pose(math::Pose3d::Zero));
      ecm.CreateComponent(c, sim::components::ParentEntity(l));
      ecm.SetParentEntity(c, l);
    }

    // Obstacles: the world file's models, as Gazebo creates them (model, link
    // and collision entities with their poses, the collision's geometry and
    // SDF, the model's SDF for <uwb:material>). The plugin skips the ground
    // plane itself. Poses must be relative to the parent (the default).
    for (const auto &worldFile : worldFiles)
    {
      sdf::Root worldRoot;
      const auto worldErrors = worldRoot.Load(worldFile);
      if (!worldErrors.empty() || !worldRoot.WorldByIndex(0))
      {
        std::cerr << worldFile << ": " << (worldErrors.empty() ? "no world" : worldErrors[0].Message()) << "\n";
        return 1;
      }
      const sdf::World &sdfWorld = *worldRoot.WorldByIndex(0);
      auto addPose = [&](sim::Entity _e, const std::string &_relativeTo, const math::Pose3d &_pose,
                         const std::string &_what)
      {
        if (!_relativeTo.empty())
        {
          std::cerr << worldFile << ": " << _what << " pose relative_to '" << _relativeTo << "' isn't supported\n";
          return false;
        }
        ecm.CreateComponent(_e, sim::components::Pose(_pose));
        return true;
      };
      for (uint64_t i = 0; i < sdfWorld.ModelCount(); ++i)
      {
        const sdf::Model &model = *sdfWorld.ModelByIndex(i);
        if (model.ModelCount() > 0)
        {
          std::cerr << worldFile << ": nested models (" << model.Name() << ") aren't supported\n";
          return 1;
        }
        const auto m = ecm.CreateEntity();
        ecm.CreateComponent(m, sim::components::Model());
        ecm.CreateComponent(m, sim::components::Name(model.Name()));
        ecm.CreateComponent(m, sim::components::ModelSdf(model));
        ecm.CreateComponent(m, sim::components::ParentEntity(world));
        ecm.SetParentEntity(m, world);
        if (!addPose(m, model.PoseRelativeTo(), model.RawPose(), model.Name())) return 1;
        for (uint64_t j = 0; j < model.LinkCount(); ++j)
        {
          const sdf::Link &link = *model.LinkByIndex(j);
          const auto l = ecm.CreateEntity();
          ecm.CreateComponent(l, sim::components::Link());
          ecm.CreateComponent(l, sim::components::Name(link.Name()));
          ecm.CreateComponent(l, sim::components::ParentEntity(m));
          ecm.SetParentEntity(l, m);
          if (!addPose(l, link.PoseRelativeTo(), link.RawPose(), model.Name() + "::" + link.Name())) return 1;
          for (uint64_t k = 0; k < link.CollisionCount(); ++k)
          {
            const sdf::Collision &collision = *link.CollisionByIndex(k);
            const auto c = ecm.CreateEntity();
            ecm.CreateComponent(c, sim::components::Collision());
            ecm.CreateComponent(c, sim::components::Name(collision.Name()));
            ecm.CreateComponent(c, sim::components::CollisionElement(collision));
            ecm.CreateComponent(c, sim::components::Geometry(*collision.Geom()));
            ecm.CreateComponent(c, sim::components::ParentEntity(l));
            ecm.SetParentEntity(c, l);
            if (!addPose(c, collision.PoseRelativeTo(), collision.RawPose(),
                         model.Name() + "::" + link.Name() + "::" + collision.Name()))
              return 1;
          }
        }
      }
    }

    // One channel per published measurement, named as in the output: each
    // anchor's id in TWR, each anchor pair "a<A>a<B>" in TDOA, paired as
    // the plugin pairs them (the plugin's default topics).
    std::vector<std::string> channels;
    std::vector<int> ids;
    for (const auto &[aid, p] : anchors) ids.push_back(aid);
    if (!tdoa)
      for (const int aid : ids) channels.push_back(std::to_string(aid));
    else if (consecutive)
      for (std::size_t i = 0; i < (ids.size() == 2 ? 1 : ids.size()); ++i)
        channels.push_back("a" + std::to_string(ids[i]) + "a" + std::to_string(ids[(i + 1) % ids.size()]));
    else
      for (std::size_t i = 1; i < ids.size(); ++i)
        channels.push_back("a" + std::to_string(ids[0]) + "a" + std::to_string(ids[i]));
    for (const auto &channel : channels)
    {
      const std::string pair = (tdoa ? channel : "a" + channel) + "t0";
      const std::string topic = tdoa ? "/uwb_gz_simulator/tdoa/" + pair : "/uwb_gz_simulator/distances/" + pair;
      const std::string truthTopic = tdoa ? "/uwb_gz_simulator/tdoa_ground_truth/" + pair
                                          : "/uwb_gz_simulator/distances_ground_truth/" + pair;
      if (!subscribed.insert(topic).second) continue;
      std::function<void(const msgs::Double &)> cb = [&, channel = channel](const msgs::Double &_m)
      { std::lock_guard<std::mutex> lock(mtx); received[channel].emplace_back(stampOf(_m), _m.data()); };
      node.Subscribe(topic, cb);
      // The plugin publishes the true value at every update, before deciding
      // whether the measurement is dropped: it marks the updates.
      std::function<void(const msgs::Double &)> gcb = [&, channel = channel](const msgs::Double &_m)
      { std::lock_guard<std::mutex> lock(mtx); truth[channel].emplace_back(stampOf(_m), _m.data()); };
      node.Subscribe(truthTopic, gcb);
    }

    const std::string xml = "<?xml version='1.0'?><sdf version='1.9'><world name='w'>"
                            "<plugin filename='x' name='custom::UWBGazeboSystem'>" + params.str() +
                            "<random_seed>" + std::to_string(seed) + "</random_seed>" +
                            (fieldSeed.empty() ? "" : "<noise_field_seed>" + fieldSeed + "</noise_field_seed>") +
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
        ecm.Component<sim::components::Pose>(tagModel)->Data() = math::Pose3d(tagTrack.At(t), tagTrack.Rot(t));
      for (const auto &[aid, track] : anchorTracks)
        ecm.Component<sim::components::Pose>(anchorModels[aid])->Data() = math::Pose3d(track.At(t), math::Quaterniond::Identity);
      system.PreUpdate(info, ecm);
    }
    // Wait until every update's true value has arrived (one per channel per
    // update), then a little longer for the last update's ranges.
    for (int waited = 0;; ++waited)
    {
      bool complete = true;
      {
        std::lock_guard<std::mutex> lock(mtx);
        for (const auto &channel : channels)
          complete = complete && truth[channel].size() >= static_cast<std::size_t>(updates);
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
    for (const auto &channel : channels)
      {
        std::map<int64_t, double> truthAt(truth[channel].begin(), truth[channel].end());
        Stamped ranges = received[channel];
        std::sort(ranges.begin(), ranges.end());
        for (const auto &[stamp, value] : ranges)
          std::cout << "M " << label << " " << channel << " " << stamp * 1e-9 << " " << truthAt.at(stamp)
                    << " " << value << "\n";
        // Updates without a range: their true distance, so reception can be
        // counted against distance.
        std::map<int64_t, double> rangeAt(ranges.begin(), ranges.end());
        for (const auto &[stamp, gt] : truthAt)
          if (rangeAt.find(stamp) == rangeAt.end())
            std::cout << "D " << label << " " << channel << " " << stamp * 1e-9 << " " << gt << "\n";
      }
    for (const auto &channel : channels)
      std::cout << "N " << label << " " << channel << " " << updates << " " << received[channel].size() << "\n";
  }
  return 0;
}
