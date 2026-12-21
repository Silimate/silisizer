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
#include <iterator>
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

// SPEF files join pins at one place with 0.001 ohm, which is no wire to put a buffer on; the bound
// sits just above it so float rounding cannot let one through
const float MIN_CUT_OHMS = 0.0011;

// How much slower a net may end to save buffers, as a part of its cell and wire delay
const double ALLOWED_LOSS = 0.01;

// Nets whose slack is within this part of the worst slack may not end slower
const double WORST_BAND = 0.1;

// A step in the cuts that options share: the cuts before it, then its own cut or the cuts after it.
struct CutStep {
  int before;
  int node;
  int after;
};

// One way to buffer the wire below a node, as the wire above it sees it, with `count` cuts. Until
// `settle` gives it a step of its own, `cuts` is the step it would take.
struct Choice {
  double load;
  double slack;
  size_t count;
  CutStep cuts;
};

// Fewest buffers first when counted, then least load, then most slack
static bool before(const Choice& a, const Choice& b, bool counted) {
  return std::make_tuple(counted ? a.count : 0, a.load, b.slack, a.count) <
         std::make_tuple(counted ? b.count : 0, b.load, a.slack, b.count);
}

// Drop the choices another beats: no more load and no less slack and, when `counted`, no more
// buffers. Load counts as delay through `ohms`, the wire from the driver, so with none it does not.
// Choices with more than `most_cuts` cuts or less than `least_slack` slack go too. `choices` comes
// as runs in `before`'s order, each ending where `ends` says.
static void prune(std::vector<Choice>& choices, std::vector<size_t> ends, double ohms, bool counted,
                  size_t most_cuts, double least_slack) {
  // Merge the runs two by two until one is left
  while (ends.size() > 1) {
    std::vector<size_t> merged;
    for (size_t r = 1; r < ends.size(); r += 2) {
      std::inplace_merge(choices.begin() + (r > 1 ? ends[r - 2] : 0), choices.begin() + ends[r - 1],
                         choices.begin() + ends[r],
                         [&](const Choice& a, const Choice& b) { return before(a, b, counted); });
      merged.push_back(ends[r]);
    }
    if (ends.size() % 2)
      merged.push_back(ends.back());
    ends = std::move(merged);
  }
  std::erase_if(choices, [&](const Choice& choice) {
    return choice.count > most_cuts || choice.slack < least_slack;
  });
  // The most slack kept at or below each load, both rising: `steps` for fewer buffers, and `most`
  // for this count so far, which comes in order of load
  std::vector<std::pair<double, double>> steps, added, merged;
  size_t count = SIZE_MAX, at = 0, kept = 0;
  double most = -INFINITY;
  for (Choice& choice : choices) {
    if ((counted ? choice.count : 0) != count) {
      // Fold the last count's steps in, keeping only those that add slack
      merged.clear();
      std::ranges::merge(steps, added, std::back_inserter(merged));
      steps.clear();
      for (const auto& step : merged) {
        if (!steps.empty() && steps.back().second >= step.second)
          continue;
        if (!steps.empty() && steps.back().first == step.first)
          steps.pop_back();
        steps.push_back(step);
      }
      added.clear();
      count = counted ? choice.count : 0;
      at = 0;
      most = -INFINITY;
    }
    const double load = ohms > 0 ? choice.load : 0;
    while (at < steps.size() && steps[at].first <= load)
      at++;
    if (std::max(most, at > 0 ? steps[at - 1].second : -INFINITY) >= choice.slack)
      continue;
    most = choice.slack;
    added.push_back({load, choice.slack});
    std::swap(choices[kept++], choice);
  }
  choices.resize(kept);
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
    // Halfway along a cut: the near half drives the buffer, the far half the wire below
    delays[n] = delays[node.parent] +
                (cut[n] ? node.ohms / 2 * (buffer.load + below[n]) + buffer.delay[rf->index()]
                        : node.ohms * below[n]);
  }
  return delays;
}

// Gives each choice a step for its cuts, only now that it is kept, so the choices made from it
// share them.
static void settle(std::vector<Choice>& choices, std::vector<CutStep>& cut_steps) {
  for (Choice& choice : choices) {
    CutStep& cuts = choice.cuts;
    if (cuts.node < 0 && (cuts.before < 0 || cuts.after < 0)) {
      cuts = {.before = std::max(cuts.before, cuts.after), .node = -1, .after = -1};
    } else {
      cut_steps.push_back(cuts);
      cuts = {.before = static_cast<int>(cut_steps.size() - 1), .node = -1, .after = -1};
    }
  }
}

// The driver's choices for the whole wire, pruned at each node as `prune` says. New cuts go in
// `cut_steps`.
static std::vector<Choice> search(const BufferedNet& net, const std::vector<double>& required,
                                  const BufferModel& buffer, bool counted, size_t most_cuts,
                                  double least_slack, std::vector<CutStep>& cut_steps) {
  const double buffer_delay = std::ranges::max(buffer.delay);  // one edge is searched: the slower
  std::vector<std::vector<Choice>> choices;
  std::vector<double> ohms{0};  // from the driver
  for (size_t n = 0; n < net.nodes.size(); n++) {
    choices.push_back(
        {{.load = net.nodes[n].load, .slack = required[n], .count = 0, .cuts = {-1, -1, -1}}});
    if (n > 0)
      ohms.push_back(ohms[net.nodes[n].parent] + net.nodes[n].ohms);
  }

  // Children come first. A node's choices, with and without a cut above it, join its parent's.
  // The lists keep their memory from node to node, as growing new ones copies and faults in pages.
  std::vector<Choice> above, buffered, joined;
  std::vector<size_t> ends;
  for (int n = net.nodes.size() - 1; n > 0; n--) {
    const BufferedNet::Node& node = net.nodes[n];
    // Choices without a cut keep their order. Those with one all have the buffer's load, so only
    // the most slack for each count can stay.
    above.clear();
    buffered.clear();
    const std::vector<Choice> below = std::move(choices[n]);  // freed once this node is done
    for (const Choice& choice : below) {
      above.push_back({.load = choice.load,
                       .slack = choice.slack - node.ohms * choice.load,
                       .count = choice.count,
                       .cuts = choice.cuts});
      if (node.ohms < MIN_CUT_OHMS)
        continue;
      const Choice cut{
          .load = buffer.load,
          .slack = choice.slack - node.ohms / 2 * (choice.load + buffer.load) - buffer_delay,
          .count = choice.count + 1,
          .cuts = {.before = choice.cuts.before, .node = n, .after = -1}};
      if (buffered.empty() || (counted && buffered.back().count != cut.count))
        buffered.push_back(cut);
      else if (cut.slack > buffered.back().slack)
        buffered.back() = cut;
    }
    const size_t unbuffered = above.size();
    above.insert(above.end(), buffered.begin(), buffered.end());
    prune(above, {unbuffered, above.size()}, ohms[node.parent], counted, most_cuts, least_slack);
    settle(above, cut_steps);
    // A side with no choices leaves none at the driver
    if (above.empty() || choices[node.parent].empty())
      return {};

    // Within one count on each side, choices rise in load and slack, so a choice is only worth
    // joining with the first on the other side that has at least its slack. Each count of the
    // outer side gives one run in order, so the side with the narrower range of counts is outer.
    const std::vector<Choice>& parent = choices[node.parent];
    const bool by_parent =
        parent.back().count - parent[0].count <= above.back().count - above[0].count;
    const std::vector<Choice>& outer = by_parent ? parent : above;
    const std::vector<Choice>& inner = by_parent ? above : parent;
    joined.clear();
    ends.clear();
    for (size_t a0 = 0, a1 = 0; a0 < outer.size(); a0 = a1) {
      while (a1 < outer.size() && (!counted || outer[a1].count == outer[a0].count))
        a1++;
      for (size_t b0 = 0, b1 = 0; b0 < inner.size(); b0 = b1) {
        while (b1 < inner.size() && (!counted || inner[b1].count == inner[b0].count))
          b1++;
        if (outer[a0].count + inner[b0].count > most_cuts)
          continue;
        for (size_t i = a0, j = b0; i < a1 && j < b1;) {
          const Choice& x = outer[i];
          const Choice& y = inner[j];
          const Choice& a = by_parent ? x : y;
          const Choice& b = by_parent ? y : x;
          joined.push_back({.load = a.load + b.load,
                            .slack = std::min(a.slack, b.slack),
                            .count = a.count + b.count,
                            .cuts = {.before = a.cuts.before, .node = -1, .after = b.cuts.before}});
          i += x.slack <= y.slack;
          j += y.slack <= x.slack;
        }
      }
      ends.push_back(joined.size());
    }
    prune(joined, ends, ohms[node.parent], counted, most_cuts, least_slack);
    settle(joined, cut_steps);
    choices[node.parent].assign(joined.begin(), joined.end());
  }
  return std::move(choices[0]);
}

Option findCuts(const BufferedNet& net, const std::vector<double>& required,
                const BufferModel& buffer, double cell, double wanted) {
  std::vector<CutStep> cut_steps;
  // Load and slack alone keep few choices: the last has the most slack any cuts give
  const Choice most = search(net, required, buffer, false, SIZE_MAX, -INFINITY, cut_steps).back();
  if (most.slack < wanted)
    return {.load = most.load, .slack = most.slack, .cuts = {}};
  // Setup if it can be met, else that slack less 1% of the driver's delay and of the critical
  // path's, taken as the earliest required time less that slack
  double least_slack = std::min(0.0, most.slack - TIME_ROUNDING);
  if (most.slack < 0)
    least_slack -= ALLOWED_LOSS * (cell + std::ranges::min(required) - most.slack);
  // With the count, only choices with that slack matter; slack only falls towards the driver, so
  // the rest can be dropped at any node. Fewer cuts keep fewer choices, so counts up to 0, 1, 3, 7
  // and so on are tried first.
  std::vector<Choice> choices;
  for (size_t most_cuts = 0; choices.empty(); most_cuts = std::min(2 * most_cuts + 1, most.count)) {
    cut_steps.clear();  // only the last pass's cuts are read
    choices = search(net, required, buffer, true, most_cuts, least_slack, cut_steps);
  }

  // The fewest cuts, with the most slack at that count
  Choice best = choices[0];
  for (const Choice& choice : choices) {
    if (choice.count == best.count && choice.slack > best.slack + TIME_ROUNDING)
      best = choice;
  }
  // Its steps backwards, so that each cut comes before the cuts below it
  Option option{.load = best.load, .slack = best.slack, .cuts = {}};
  std::vector<std::pair<int, int>> todo{{best.cuts.before, -1}};  // a step to unroll, or a cut
  while (!todo.empty()) {
    const auto [step, node] = todo.back();
    todo.pop_back();
    if (node >= 0) {
      option.cuts.push_back(node);
    } else if (step >= 0) {
      todo.push_back({cut_steps[step].before, -1});
      todo.push_back({-1, cut_steps[step].node});
      todo.push_back({cut_steps[step].after, -1});
    }
  }
  return option;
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
      // A buffer's delay is taken as one number, as from a scalar table
      float delay, slew;
      arc->gateModel(sta->cmdScene(), sta::MinMax::max())->gateDelay(nullptr, 0, 0, delay, slew);
      model_.delay[arc->toEdge()->asRiseFall()->index()] = delay;
    }
  }
}

BufferedNet BufferEditor::readNet(sta::Vertex* driver) const {
  const sta::Parasitic* rc = parasitics_->findParasiticNetwork(driver->pin());
  // Pin caps in the RC would count twice, and a buffer could cut another driver off the loads
  if (!rc || parasitics_->includesPinCaps(rc) ||
      network_->drivers(parasitics_->net(rc))->size() > 1)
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
    BufferedNet::Node& node = net.nodes[n];  // filled before the pushes below can move it
    node.pin = parasitics_->pin(walk[n]);
    node.cap = parasitics_->nodeGndCap(walk[n]);
    node.load = node.cap;
    if (node.pin) {
      node.load += pinLoad(node.pin);
      ports += network_->isTopLevelPort(node.pin);
    }
    for (const sta::ParasiticResistor* resistor : touching[walk[n]]) {
      sta::ParasiticNode* to = parasitics_->otherNode(resistor, walk[n]);
      if (!index.emplace(to, walk.size()).second)  // the parent, or the far side of a loop
        continue;
      walk.push_back(to);
      net.nodes.push_back({.parent = static_cast<int>(n),
                           .resistor = parasitics_->id(resistor),
                           .ohms = parasitics_->value(resistor)});
    }
  }
  // Only one part can keep a port's net, and only a tree that reaches every node can be rebuilt
  if (ports > 1 || net.nodes.size() != parasitics_->nodes(rc).size() ||
      parasitics_->resistors(rc).size() + 1 != net.nodes.size())
    return {};

  const sta::Graph* graph = sta_->graph();
  const sta::Sdc* sdc = sta_->cmdSdc();
  sta::VertexOutEdgeIterator edges(driver, graph);
  while (edges.hasNext()) {
    sta::Edge* edge = edges.next();
    if (!edge->isWire())
      continue;
    // A load the tree misses cannot be rebuilt, and a disabled wire would come back via a buffer
    auto load = index.find(parasitics_->findParasiticNode(rc, edge->to(graph)->pin()));
    if (load == index.end() || sdc->isDisabledConstraint(edge))
      return {};
    net.loads.emplace_back(edge, load->second);
  }
  return net;
}

// What the pin adds to the wire's load in the timer; a node has one load, so the larger edge's.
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
  // Part 0 of the wire is the driver's; part i + 1 is what buffer i drives
  sta::Instance* parent = network_->instance(net.net);
  std::vector<sta::Instance*> buffers;
  std::vector<sta::Net*> part_nets{net.net};
  std::vector<int> part(net.nodes.size());
  for (int n : net.cuts) {
    // A name no instance has, whose net name is free too
    std::string name;
    do
      name = "tbuf_" + std::to_string(next_name_++);
    while (network_->findChild(parent, name) || network_->findNet(parent, name + "_net"));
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

  // The new RCs replace the old before any pin moves, so moving a pin has none to patch
  std::vector<sta::Parasitic*> part_rcs;
  for (const sta::Net* part_net : part_nets)
    part_rcs.push_back(parasitics_->makeParasiticNetwork(part_net, false));
  std::vector<sta::ParasiticNode*> rc_nodes;
  for (size_t n = 0; n < part.size(); n++) {
    const BufferedNet::Node& node = net.nodes[n];
    sta::Net* part_net = part_nets[part[n]];
    if (node.pin && part_net != net.net) {  // the pin moves to its part's new net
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

  // Halving a cut segment makes two pi models: a quarter of its cap moves from each end to the
  // buffer pin facing it. The two moves cancel in the delay to every load.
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
    // The segment's cap is its share of the net's by resistance, as on an even wire, but no end
    // gives more than it holds
    const float quarter_cap =
        std::min<double>({cap * node.ohms / ohms / 4, parasitics_->nodeGndCap(near),
                          parasitics_->nodeGndCap(far)});
    parasitics_->incrCap(near, -quarter_cap);
    parasitics_->incrCap(in, quarter_cap);
    parasitics_->incrCap(out, quarter_cap);
    parasitics_->incrCap(far, -quarter_cap);
  }
  return buffers;
}

// Drivers of nets that a hierarchical pin or net in a -through ties to their loads, or with any pin
// given a constant: buffers would take loads out from behind the pin
static sta::PinSet constrainedDrivers(Silisizer* sta) {
  sta::PinSet drivers(sta->network());
  const sta::Sdc* sdc = sta->cmdSdc();
  for (const sta::ExceptionPath* exception : sdc->exceptions()) {
    if (!exception->thrus())
      continue;
    for (sta::ExceptionThru* thru : *exception->thrus()) {
      if (thru->edges()) {
        for (const auto& [driver, load] : *thru->edges())
          drivers.insert(driver);
      }
    }
  }
  for (const sta::LogicValueMap* values : {&sdc->logicValues(), &sdc->caseLogicValues()}) {
    for (const auto& [pin, value] : *values) {
      if (const sta::PinSet* pin_drivers = sta->network()->drivers(pin))
        drivers.insert(pin_drivers->begin(), pin_drivers->end());
    }
  }
  return drivers;
}

// Plans cuts from the endpoints back, so each net sees the slack the nets after it gained. Cell
// delays are taken as fixed, as from scalar tables, so setting the new wire delays is enough;
// nothing is inserted.
class BufferPlanner : public sta::RequiredVisitor {
 public:
  BufferPlanner(Silisizer* sta, const BufferEditor& editor)
      : sta::RequiredVisitor(sta),
        sta_(sta),
        editor_(editor),
        constrained_(constrainedDrivers(sta)) {}

  // Choose each late net's cuts: the fewest that meet setup, else the fewest that come within an
  // allowance of the most slack. With `trim`, choose again with the fewest buffers that keep each
  // net about as fast.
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
      // The trim also revisits the nets walk 1 read, which may no longer be late
      if (slack < 0 || nets_.contains(graph_->id(vertex)))
        search_->requiredIterator()->enqueue(vertex);
    }
    search_->requiredIterator()->visit(0, this);
  }

  void visit(sta::Vertex* vertex) override {
    findRequired(vertex);
    // A new plan changes the driver's required time
    if (vertex->isDriver(network_) && planNet(vertex))
      findRequired(vertex);
  }

  const std::map<sta::VertexId, BufferedNet>& nets() const { return nets_; }

 private:
  // As the timer finds them, but a trim moves a late endpoint's to its arrival, so each net keeps
  // the fewest buffers that hold walk 1's arrivals rather than seeking more slack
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

  // The driving cell's slowest delay
  double cellDelay(sta::Vertex* driver) const {
    const size_t late = sta_->cmdScene()->dcalcAnalysisPtIndex(sta::MinMax::max());
    double cell = 0;
    sta::VertexInEdgeIterator edges(driver, graph_);
    while (edges.hasNext()) {
      const sta::Edge* edge = edges.next();
      for (const sta::TimingArc* arc : edge->timingArcSet()->arcs())
        cell = std::max<double>(cell, sta::delayAsFloat(graph_->arcDelay(edge, arc, late)));
    }
    return cell;
  }

  // How much slower the trim may leave a net
  double allowedLoss(sta::Vertex* driver, const BufferedNet& net, double cell) {
    if (late_slack_[driver] <= worst_ * (1 - WORST_BAND))
      return 0;
    // Either edge would do to size a 1% allowance
    const std::vector<double> wire = wireDelays(net, editor_.model(), sta::RiseFall::fall());
    return ALLOWED_LOSS * (cell + std::ranges::max(wire));
  }

  // Choose a net's cuts. False if they stay as they are.
  bool planNet(sta::Vertex* driver) {
    const double slack = worstSlack(driver);
    const sta::VertexId id = graph_->id(driver);
    // Walk 1 reads each late data net a cell drives; the trim revisits the nets it read
    if (!trim_ && slack < 0 && !network_->isTopLevelPort(driver->pin()) &&
        !sta_->isClock(driver->pin(), sta_->cmdMode()) && !constrained_.contains(driver->pin()))
      nets_[id] = editor_.readNet(driver);
    const auto found = nets_.find(id);
    if (found == nets_.end())
      return false;
    BufferedNet& net = found->second;
    if (trim_ ? net.cuts.empty() : net.nodes.empty())
      return false;

    const double cell = cellDelay(driver);
    const double loss = trim_ ? allowedLoss(driver, net, cell) + TIME_ROUNDING : 0;
    const size_t late = sta_->cmdScene()->dcalcAnalysisPtIndex(sta::MinMax::max());
    std::vector<double> required(net.nodes.size(), INFINITY);
    for (const auto& [edge, n] : net.loads) {
      sta::Vertex* load = edge->to(graph_);
      sta::VertexPathIterator paths = latePaths(load);
      while (paths.hasNext()) {
        const sta::Path* path = paths.next();
        const double time =
            sta::delayAsFloat(path->slack(this)) +
            sta::delayAsFloat(graph_->wireArcDelay(edge, path->transition(this), late));
        required[n] = std::min(required[n], time);
      }
      // A load late before the trim may end slower by the net's allowance and by what the nets
      // after it lost; the others must still meet setup
      if (trim_ && late_slack_.contains(load))
        required[n] += loss - std::min(worstSlack(load), 0.0);
    }
    // The search charges a buffer's slower edge, so in the trim it can find the net's cuts short of
    // the arrivals they keep in the timer. They then stay: the trim drops buffers, never adds them.
    const double wanted = trim_ ? 0 : slack;
    const Option best = findCuts(net, required, editor_.model(), cell, wanted);
    if (best.slack < wanted || best.cuts == net.cuts ||
        (trim_ && best.cuts.size() > net.cuts.size()))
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
  std::map<sta::VertexId, BufferedNet> nets_;  // by driver id, which fixes the buffer names' order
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
  BufferEditor editor(this, cell);
  if (std::isnan(editor.model().delay[0]) || std::isnan(editor.model().delay[1])) {
    std::cerr << "insert_buffers: " << cell_name << " lacks a rise or fall delay" << std::endl;
    return 1;
  }

  const std::string data_dir = std::string(workdir) + "/data";
  const std::string path = data_dir + "/inserted_buffers.tsv";
  std::error_code ec;
  std::filesystem::create_directories(data_dir, ec);
  std::ofstream file(path);
  if (!file) {
    std::cerr << "insert_buffers: cannot write " << path << std::endl;
    return 1;
  }
  file << "Module\tInstance\tCell\tNet\tResistor\n";

  // Builds the graph the planner copies with the timer's state, and the clock network isClock reads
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
           << network->pathName(net.net) << "\t" << net.nodes[net.cuts[i]].resistor << "\n";
    }
    count += buffers.size();
  }
  // The timer still has the plan's delays, arrivals and required times
  delaysInvalid();
  std::cout << "Inserted " << count << " buffers" << std::endl;
  file.close();
  if (file.fail()) {
    std::cerr << "insert_buffers: cannot write " << path << std::endl;
    return 1;
  }
  return 0;
}

}  // namespace silisizer
