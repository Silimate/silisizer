// Buffer: plan buffers on placed nets that fail setup, and put them in
// Copyright (c) 2024, Silimate Inc.
//
// This program is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by
// the Free Software Foundation, either version 3 of the License, or
// (at your option) any later version.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
// GNU General Public License for more details.
//
// You should have received a copy of the GNU General Public License
// along with this program. If not, see <https://www.gnu.org/licenses/>.


#include "Buffer.h"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <string>
#include <tuple>
#include <unordered_map>
#include <utility>
#include <vector>

#include "sta/Bfs.hh"
#include "sta/ExceptionPath.hh"
#include "sta/Graph.hh"
#include "sta/Liberty.hh"
#include "sta/Network.hh"
#include "sta/Parasitics.hh"
#include "sta/Path.hh"
#include "sta/Scene.hh"
#include "sta/Sdc.hh"
#include "sta/Search.hh"
#include "sta/TimingArc.hh"
#include "sta/TimingModel.hh"

namespace silisizer {

// SPEF files join pins at one place with 0.001 ohm, which is no wire to put a buffer on
const float MIN_CUT_OHMS = 0.0011;

// Options to keep at a node
const size_t MAX_OPTIONS = 400;

// Drop an option when another has no more buffers or load and no less slack. Past MAX_OPTIONS,
// those two loosen until few enough are left; `ohms` is what the load is driven through.
static void prune(std::vector<Option>& options, double ohms) {
  std::sort(options.begin(), options.end(), [](const Option& a, const Option& b) {
    return std::make_tuple(a.cuts.size(), a.load, b.slack) <
           std::make_tuple(b.cuts.size(), b.load, a.slack);
  });
  double tolerance = 0;
  do {
    size_t kept = 0;
    for (Option& option : options) {
      bool worse = false;
      for (size_t i = 0; i < kept && !worse; i++)
        worse = ohms * (options[i].load - option.load) <= tolerance &&
                options[i].slack + tolerance >= option.slack;
      if (!worse)
        std::swap(options[kept++], option);
    }
    options.resize(kept);
    tolerance = std::max(2 * tolerance, 1e-14);
  } while (options.size() > MAX_OPTIONS);
}

std::vector<double> wireDelays(const BufferedNet& net, const BufferModel& buffer,
                               const sta::RiseFall* rf) {
  std::vector<bool> cut(net.nodes.size());
  for (int n : net.cuts)
    cut[n] = true;
  std::vector<double> below(net.nodes.size());  // the load up to the next buffers
  for (int n = net.nodes.size() - 1; n > 0; n--) {
    below[n] += net.nodes[n].load;
    below[net.nodes[n].parent] += cut[n] ? buffer.load : below[n];
  }
  std::vector<double> delays(net.nodes.size());
  for (size_t n = 1; n < delays.size(); n++) {
    const BufferedNet::Node& node = net.nodes[n];
    delays[n] = delays[node.parent] +
                (cut[n] ? node.ohms / 2 * (buffer.load + below[n]) + buffer.delay[rf->index()]
                        : node.ohms * below[n]);
  }
  return delays;
}

Option findCuts(const BufferedNet& net, const std::vector<double>& required,
                const BufferModel& buffer) {
  const double buffer_delay = std::ranges::max(buffer.delay);
  std::vector<std::vector<Option>> options;
  std::vector<double> ohms{0};  // from the driver
  for (size_t n = 0; n < net.nodes.size(); n++) {
    options.push_back({{.load = net.nodes[n].load, .slack = required[n], .cuts = {}}});
    if (n > 0)
      ohms.push_back(ohms[net.nodes[n].parent] + net.nodes[n].ohms);
  }

  // Children come first. A node's options, with and without a cut above it, join its parent's.
  for (int n = net.nodes.size() - 1; n > 0; n--) {
    const BufferedNet::Node& node = net.nodes[n];
    std::vector<Option> above;
    for (const Option& option : options[n]) {
      above.push_back({.load = option.load,
                       .slack = option.slack - node.ohms * option.load,
                       .cuts = option.cuts});
      if (node.ohms < MIN_CUT_OHMS)
        continue;
      above.push_back({.load = buffer.load,
                       .slack = option.slack - node.ohms / 2 * (option.load + buffer.load) -
                                buffer_delay,
                       .cuts = option.cuts});
      above.back().cuts.push_back(n);
    }
    options[n] = {};
    prune(above, ohms[node.parent]);

    std::vector<Option> joined;
    for (const Option& a : options[node.parent]) {
      for (const Option& b : above) {
        joined.push_back({.load = a.load + b.load,
                          .slack = std::min(a.slack, b.slack),
                          .cuts = a.cuts});
        joined.back().cuts.insert(joined.back().cuts.end(), b.cuts.begin(), b.cuts.end());
      }
    }
    prune(joined, ohms[node.parent]);
    options[node.parent] = std::move(joined);
  }

  // Options are in order of count, so the first to meet setup have the fewest buffers
  Option best = options[0][0];
  for (const Option& option : options[0]) {
    if (option.slack > best.slack + TIME_ROUNDING &&
        (best.slack < 0 || option.cuts.size() == best.cuts.size()))
      best = option;
  }
  std::ranges::reverse(best.cuts);  // from the driver out
  return best;
}

BufferEditor::BufferEditor(Silisizer* sta, sta::LibertyCell* cell)
    : sta_(sta),
      network_(sta->network()),
      parasitics_(sta->cmdScene()->parasitics(sta::MinMax::max())),
      cell_(cell) {
  cell->bufferPorts(input_, output_);
  model_.load = input_->capacitance();
  for (const sta::TimingArcSet* arcs : cell->timingArcSets(input_, output_)) {
    for (const sta::TimingArc* arc : arcs->arcs()) {
      // With no slew and no load: a buffer's delay is one number here
      float delay, slew;
      arc->gateModel(sta->cmdScene(), sta::MinMax::max())->gateDelay(nullptr, 0, 0, delay, slew);
      model_.delay[arc->toEdge()->asRiseFall()->index()] = delay;
    }
  }
}

BufferedNet BufferEditor::readNet(sta::Vertex* driver) const {
  const sta::Parasitic* rc = parasitics_->findParasiticNetwork(driver->pin());
  if (!rc)
    return {};
  BufferedNet net;
  net.net = const_cast<sta::Net*>(parasitics_->net(rc));

  // Walk the tree out from the driver
  sta::ParasiticNodeResistorMap touching = parasitics_->parasiticNodeResistorMap(rc);
  std::vector<sta::ParasiticNode*> walk{parasitics_->findParasiticNode(rc, driver->pin())};
  if (!walk[0])
    return {};
  std::unordered_map<const sta::ParasiticNode*, int> index{{walk[0], 0}};
  net.nodes.emplace_back();
  int ports = 0;
  for (size_t n = 0; n < walk.size(); n++) {
    BufferedNet::Node& node = net.nodes[n];
    node.pin = parasitics_->pin(walk[n]);
    node.cap = parasitics_->nodeGndCap(walk[n]);
    node.load = node.cap;
    if (node.pin) {
      node.load += pinLoad(node.pin);
      ports += network_->isTopLevelPort(node.pin);
    }
    for (const sta::ParasiticResistor* resistor : touching[walk[n]]) {
      sta::ParasiticNode* to = parasitics_->otherNode(resistor, walk[n]);
      if (!index.emplace(to, walk.size()).second)
        continue;
      walk.push_back(to);
      net.nodes.push_back({.parent = static_cast<int>(n),
                           .resistor = parasitics_->id(resistor),
                           .ohms = parasitics_->value(resistor)});
    }
  }
  if (ports > 1)
    return {};

  const sta::Graph* graph = sta_->graph();
  sta::VertexOutEdgeIterator edges(driver, graph);
  while (edges.hasNext()) {
    sta::Edge* edge = edges.next();
    if (!edge->isWire())
      continue;
    auto load = index.find(parasitics_->findParasiticNode(rc, edge->to(graph)->pin()));
    if (load == index.end())
      return {};
    net.loads.emplace_back(edge, load->second);
  }
  return net;
}

// What the pin adds to the wire's load in the timer, the larger of its two edges.
float BufferEditor::pinLoad(const sta::Pin* pin) const {
  const sta::Scene* scene = sta_->cmdScene();
  const sta::Sdc* sdc = scene->sdc();
  float load = 0;
  for (const sta::RiseFall* rf : sta::RiseFall::range()) {
    if (network_->isTopLevelPort(pin))
      load = std::max(load, sdc->portExtCap(network_->port(pin), rf, sta::MinMax::max()));
    else
      load = std::max(load, sdc->pinCapacitance(pin, rf, scene, sta::MinMax::max()));
  }
  return load;
}

std::vector<sta::Instance*> BufferEditor::insert(const BufferedNet& net) {
  // The old RC goes first, so moving a pin has none to patch
  parasitics_->deleteParasitics(net.net);

  // Part 0 of the wire is the driver's; part i + 1 is what buffer i drives
  sta::Instance* parent = network_->instance(net.net);
  std::vector<sta::Instance*> buffers;
  std::vector<sta::Net*> part_nets{net.net};
  std::vector<int> part(net.nodes.size());
  for (int n : net.cuts) {
    const std::string name = newBufferName(parent);
    buffers.push_back(sta_->makeInstance(name.c_str(), cell_, parent));
    part_nets.push_back(sta_->makeNet((name + "_net").c_str(), parent));
    part[n] = buffers.size();
  }
  int port_part = 0;
  double cap = 0;
  double ohms = 0;
  for (size_t n = 0; n < part.size(); n++) {
    const BufferedNet::Node& node = net.nodes[n];
    if (!part[n])
      part[n] = part[node.parent];
    if (node.pin && network_->isTopLevelPort(node.pin))
      port_part = part[n];
    cap += node.cap;
    ohms += node.ohms;
  }
  // A top-level port keeps its net
  std::swap(part_nets[0], part_nets[port_part]);

  std::vector<sta::Parasitic*> part_rcs;
  for (const sta::Net* part_net : part_nets)
    part_rcs.push_back(parasitics_->makeParasiticNetwork(part_net, false));
  std::vector<sta::ParasiticNode*> rc_nodes;
  for (size_t n = 0; n < part.size(); n++) {
    const BufferedNet::Node& node = net.nodes[n];
    sta::Net* part_net = part_nets[part[n]];
    if (node.pin && part_net != net.net) {
      sta::Instance* inst = network_->instance(node.pin);
      sta::Port* port = network_->port(node.pin);
      sta_->disconnectPin(const_cast<sta::Pin*>(node.pin));
      sta_->connectPin(inst, port, part_net);
    }
    sta::Parasitic* rc = part_rcs[part[n]];
    rc_nodes.push_back(node.pin ? parasitics_->ensureParasiticNode(rc, node.pin, network_)
                                : parasitics_->ensureParasiticNode(rc, part_net, n, network_));
    parasitics_->incrCap(rc_nodes[n], node.cap);
    if (n > 0 && part[n] == part[node.parent])
      parasitics_->makeResistor(rc, node.resistor, node.ohms, rc_nodes[node.parent], rc_nodes[n]);
  }

  // A cut segment's cap is shared by length: a quarter goes from each end to the facing buffer pin
  for (size_t i = 0; i < buffers.size(); i++) {
    const BufferedNet::Node& node = net.nodes[net.cuts[i]];
    const int above = part[node.parent];
    const int below = i + 1;
    sta_->connectPin(buffers[i], input_, part_nets[above]);
    sta_->connectPin(buffers[i], output_, part_nets[below]);
    sta::ParasiticNode* near = rc_nodes[node.parent];
    sta::ParasiticNode* in = parasitics_->ensureParasiticNode(
        part_rcs[above], network_->findPin(buffers[i], input_), network_);
    sta::ParasiticNode* out = parasitics_->ensureParasiticNode(
        part_rcs[below], network_->findPin(buffers[i], output_), network_);
    sta::ParasiticNode* far = rc_nodes[net.cuts[i]];
    parasitics_->makeResistor(part_rcs[above], node.resistor, node.ohms / 2, near, in);
    parasitics_->makeResistor(part_rcs[below], node.resistor, node.ohms / 2, out, far);
    const float quarter_cap = cap * node.ohms / ohms / 4;
    parasitics_->incrCap(near, -quarter_cap);
    parasitics_->incrCap(in, quarter_cap);
    parasitics_->incrCap(out, quarter_cap);
    parasitics_->incrCap(far, -quarter_cap);
  }
  return buffers;
}

// A name no instance has, whose net name is free too.
std::string BufferEditor::newBufferName(const sta::Instance* parent) {
  std::string name;
  do {
    name = "tbuf_" + std::to_string(next_name_++);
  } while (network_->findChild(parent, name) || network_->findNet(parent, name + "_net"));
  return name;
}

// How much slower a net may end to save buffers, as a part of its cell and wire delay
const double ALLOWED_LOSS = 0.01;

// Nets whose slack is within this part of the worst slack may not end slower
const double WORST_BAND = 0.1;

// Drivers of nets with a hierarchical pin or net that a constraint names, which buffers would take
// loads out of
static sta::PinSet constrainedDrivers(Silisizer* sta) {
  sta::PinSet drivers(sta->network());
  for (const sta::ExceptionPath* exception : sta->cmdSdc()->exceptions()) {
    if (!exception->thrus())
      continue;
    for (sta::ExceptionThru* thru : *exception->thrus()) {
      if (thru->edges()) {
        for (const auto& [driver, load] : *thru->edges())
          drivers.insert(driver);
      }
    }
  }
  for (const auto& [pin, value] : sta->cmdSdc()->caseLogicValues()) {
    if (const sta::PinSet* case_drivers = sta->network()->drivers(pin))
      drivers.insert(case_drivers->begin(), case_drivers->end());
  }
  return drivers;
}

// Plans cuts from the endpoints back, so each net sees the slack the nets after it gained. A cell's
// delay does not depend on its wire, so setting the new wire delays is enough; nothing is inserted.
class BufferPlanner : public sta::RequiredVisitor {
 public:
  BufferPlanner(Silisizer* sta, const BufferEditor& editor)
      : sta::RequiredVisitor(sta),
        sta_(sta),
        editor_(editor),
        constrained_(constrainedDrivers(sta)) {}

  // Choose the cuts that give every late net the most slack. With `trim`, choose again with the
  // fewest buffers that keep each net about as fast.
  void walk(bool trim) {
    trim_ = trim;
    sta_->findRequireds();
    worst_ = sta::delayAsFloat(sta_->worstSlack(sta::MinMax::max()));
    late_slack_.clear();
    sta::VertexIterator vertices(graph_);
    while (vertices.hasNext()) {
      sta::Vertex* vertex = vertices.next();
      const double slack = worstSlack(vertex);
      if (slack < 0)
        late_slack_[vertex] = slack;
      if (slack < 0 || nets_.contains(graph_->id(vertex)))
        search_->requiredIterator()->enqueue(vertex);
    }
    search_->requiredIterator()->visit(0, this);
  }

  void visit(sta::Vertex* vertex) override {
    findRequired(vertex);
    if (vertex->isDriver(network_) && planNet(vertex))
      findRequired(vertex);
  }

  const std::map<sta::VertexId, BufferedNet>& nets() const { return nets_; }

 private:
  // As the timer finds them, but a trim moves a late endpoint's so that it has no slack
  void findRequired(sta::Vertex* vertex) {
    sta::RequiredVisitor::visit(vertex);
    const double slack = worstSlack(vertex);
    if (!trim_ || slack >= 0 || !search_->isEndpoint(vertex))
      return;
    sta::VertexPathIterator paths = latePaths(vertex);
    while (paths.hasNext()) {
      sta::Path* path = paths.next();
      if (path->slack(this) < 0)
        path->setRequired(sta::delayAsFloat(path->required()) - slack + TIME_ROUNDING);
    }
    search_->requiredIterator()->enqueueFanin(vertex);
  }

  sta::VertexPathIterator latePaths(sta::Vertex* vertex) const {
    return sta::VertexPathIterator(vertex, sta_->cmdScene(), sta::MinMax::max(), nullptr, this);
  }

  double worstSlack(sta::Vertex* vertex) const {
    double worst = INFINITY;
    sta::VertexPathIterator paths = latePaths(vertex);
    while (paths.hasNext())
      worst = std::min<double>(worst, sta::delayAsFloat(paths.next()->slack(this)));
    return worst;
  }

  // How much slower the trim may leave a net
  double allowedLoss(sta::Vertex* driver, const BufferedNet& net) {
    if (late_slack_[driver] <= worst_ * (1 - WORST_BAND))
      return 0;
    const size_t late = sta_->cmdScene()->dcalcAnalysisPtIndex(sta::MinMax::max());
    double cell = 0;
    sta::VertexInEdgeIterator edges(driver, graph_);
    while (edges.hasNext()) {
      const sta::Edge* edge = edges.next();
      for (const sta::TimingArc* arc : edge->timingArcSet()->arcs())
        cell = std::max<double>(cell, sta::delayAsFloat(graph_->arcDelay(edge, arc, late)));
    }
    const std::vector<double> wire = wireDelays(net, editor_.model(), sta::RiseFall::fall());
    return ALLOWED_LOSS * (cell + std::ranges::max(wire));
  }

  // Choose a net's cuts. False if they stay as they are.
  bool planNet(sta::Vertex* driver) {
    const double slack = worstSlack(driver);
    BufferedNet& net = nets_[graph_->id(driver)];
    if (!trim_ && slack < 0 && !sta_->isClock(driver->pin(), sta_->cmdMode()) &&
        !constrained_.contains(driver->pin()))
      net = editor_.readNet(driver);
    if (trim_ ? net.cuts.empty() : net.nodes.empty())
      return false;

    // The nets after this one may have ended slower too
    const double give =
        trim_ ? allowedLoss(driver, net) - std::min(slack, 0.0) + TIME_ROUNDING : 0;
    const size_t late = sta_->cmdScene()->dcalcAnalysisPtIndex(sta::MinMax::max());
    std::vector<double> required(net.nodes.size(), INFINITY);
    for (const auto& [edge, n] : net.loads) {
      sta::VertexPathIterator paths = latePaths(edge->to(graph_));
      while (paths.hasNext()) {
        const sta::Path* path = paths.next();
        const double time =
            sta::delayAsFloat(path->slack(this)) +
            sta::delayAsFloat(graph_->wireArcDelay(edge, path->transition(this), late));
        required[n] = std::min(required[n], time);
      }
      if (late_slack_.contains(edge->to(graph_)))
        required[n] += give;
    }
    const Option best = findCuts(net, required, editor_.model());
    // The search charges a buffer's slower edge and thins its options on a big net, so it can fall
    // short of the cuts the net has
    if (best.slack < (trim_ ? 0 : slack) || best.cuts == net.cuts)
      return false;
    net.cuts = best.cuts;
    for (const sta::RiseFall* rf : sta::RiseFall::range()) {
      const std::vector<double> delays = wireDelays(net, editor_.model(), rf);
      for (const auto& [edge, n] : net.loads) {
        graph_->setWireArcDelay(edge, rf, late, delays[n]);
        search_->arrivalInvalid(edge->to(graph_));
      }
    }
    return true;
  }

  Silisizer* sta_;
  const BufferEditor& editor_;
  const sta::PinSet constrained_;
  std::map<sta::VertexId, BufferedNet> nets_;  // by driver
  std::unordered_map<const sta::Vertex*, double> late_slack_;  // of late pins, before the walk
  double worst_ = 0;
  bool trim_ = false;
};

// Insert buffers on failing data nets, and write the ones kept to data/inserted_buffers.tsv.
int Silisizer::insertBuffers(const char* workdir, const char* cell_name) {
  sta::Network* network = this->network();
  sta::LibertyCell* cell = network->findLibertyCell(cell_name);
  if (!cell || !cell->isBuffer()) {
    std::cerr << "insert_buffers: no buffer cell " << cell_name << std::endl;
    return 1;
  }

  const std::string data_dir = std::string(workdir) + "/data";
  const std::string path = data_dir + "/inserted_buffers.tsv";
  std::error_code ec;
  std::filesystem::create_directories(data_dir, ec);
  std::ofstream file(path);
  file << "Module\tInstance\tCell\tNet\tResistor\tFraction\n";

  BufferEditor editor(this, cell);
  ensureClkNetwork(cmdMode());
  BufferPlanner planner(this, editor);
  planner.walk(false);
  planner.walk(true);

  int count = 0;
  for (const auto& [driver, net] : planner.nets()) {
    if (net.cuts.empty())
      continue;
    const std::vector<sta::Instance*> buffers = editor.insert(net);
    for (size_t i = 0; i < buffers.size(); i++) {
      file << reverseOpenSTANaming(network->cellName(network->parent(buffers[i]))) << "\t"
           << network->name(buffers[i]) << "\t" << cell->name() << "\t"
           << network->pathName(net.net) << "\t" << net.nodes[net.cuts[i]].resistor << "\t0.5\n";
    }
    count += buffers.size();
  }
  // The timer still has the plan's delays, arrivals and required times
  delaysInvalid();
  arrivalsInvalid();
  std::cout << "Inserted " << count << " buffers" << std::endl;
  file.close();
  if (file.fail()) {
    std::cerr << "insert_buffers: cannot write " << path << std::endl;
    return 1;
  }
  return 0;
}

}  // namespace silisizer
