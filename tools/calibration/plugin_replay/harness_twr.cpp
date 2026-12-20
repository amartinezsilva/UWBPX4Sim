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
// Output: R <label> <anchor id> <true distance cm> <range cm>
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
#include <fstream>
#include <iostream>
#include <map>
#include <mutex>
#include <sstream>
#include <thread>

using namespace gz;

int main(int argc, char **argv)
{
  if (argc < 4) { std::cerr << "usage\n"; return 1; }
  common::Console::SetVerbosity(1);
  std::ifstream paramFile(argv[1]);
  std::stringstream params; params << paramFile.rdbuf();
  const double seconds = std::stod(argv[3]);

  std::mutex mtx;
  std::map<int, std::vector<double>> received;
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
    math::Vector3d tag;
    std::string line;
    while (std::getline(setup, line))
    {
      std::istringstream fields(line);
      std::string key; int id; double x, y, z, bias;
      if (!(fields >> key >> id >> x >> y >> z)) continue;
      if (key == "anchor")
      {
        anchors[id] = {x, y, z};
        if (fields >> bias) anchorBiasCm[id] = bias;
      }
      else tag = {x, y, z};
    }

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
    for (const auto &[aid, p] : anchors)
    {
      const std::string model = "anchor" + std::to_string(aid);
      const std::string link = "uwb_anchor_" + std::to_string(aid);
      const auto m = addModelLink(model, link, p);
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
    addModelLink("tag", "uwb_tag_0", tag);

    for (const auto &[aid, p] : anchors)
    {
      if (subscribed[aid]) continue;
      std::function<void(const msgs::Double &)> cb = [&, aid = aid](const msgs::Double &_m)
      { std::lock_guard<std::mutex> lock(mtx); received[aid].push_back(_m.data()); };
      node.Subscribe("/uwb_gz_simulator/distances/a" + std::to_string(aid) + "t0", cb);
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

    { std::lock_guard<std::mutex> lock(mtx); received.clear(); }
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
      system.PreUpdate(info, ecm);
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    std::lock_guard<std::mutex> lock(mtx);
    for (const auto &[aid, p] : anchors)
    {
      const double gt = tag.Distance(p) * 100.0;
      for (const double v : received[aid])
        std::cout << "R " << label << " " << aid << " " << gt << " " << v << "\n";
      std::cout << "N " << label << " " << aid << " " << updates << " " << received[aid].size() << "\n";
    }
  }
  return 0;
}
