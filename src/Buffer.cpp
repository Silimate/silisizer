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
#include <numbers>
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
#include "sta/PortDirection.hh"
#include "sta/Scene.hh"
#include "sta/Sdc.hh"
#include "sta/Search.hh"
#include "sta/TimingArc.hh"
#include "sta/TimingModel.hh"

namespace silisizer {

// Share of its cell and wire delay a net may lose to save buffers
const double ALLOWED_LOSS = 0.01;

// The trim may not slow a net whose slack is within this share of the worst
const double WORST_BAND = 0.1;

// Cuts that choices share: `before`'s, then cut `node`, then `after`'s
struct CutStep {
  int before = -1;  // -1 is none
  int node = -1;
  int after = -1;
};

// One way to buffer the wire below a node, as the wire above sees it
struct Choice {
  double load;
  double slack;
  size_t count;
  CutStep step;  // the step it would add; once settled, `before` is its own
};

// Merges the runs `ends` marks, then drops the choices out of bounds or beaten
static void prune(std::vector<Choice>& choices, const std::vector<size_t>& ends,
                  bool wired, bool counted, double least_slack) {
  // Fewest cuts first when counted, then least load, most slack, fewest cuts
  const auto before = [&](const Choice& a, const Choice& b) {
    return std::make_tuple(counted ? a.count : 0, a.load, b.slack, a.count) <
           std::make_tuple(counted ? b.count : 0, b.load, a.slack, b.count);
  };
  // Merge the runs two by two, in rounds of doubling width
  for (size_t w = 1; w < ends.size(); w *= 2) {
    for (size_t r = w; r < ends.size(); r += 2 * w) {
      std::inplace_merge(
          choices.begin() + (r > w ? ends[r - w - 1] : 0),
          choices.begin() + ends[r - 1],
          choices.begin() + ends[std::min(r + w, ends.size()) - 1], before);
    }
  }
  // Most slack at each load or less: `steps` for fewer cuts, `front` with these
  std::vector<std::pair<double, double>> steps, front;
  size_t count = SIZE_MAX, at = 0, kept = 0;
  for (Choice& choice : choices) {
    if (choice.slack < least_slack) continue;
    if ((counted ? choice.count : 0) != count) {
      // The steps past the last count's loads finish its front
      for (; at < steps.size(); at++) {
        if (front.empty() || steps[at].second > front.back().second)
          front.push_back(steps[at]);
      }
      std::swap(steps, front);
      front.clear();
      count = counted ? choice.count : 0;
      at = 0;
    }
    // With no wire to the driver, load costs no delay
    const double load = wired ? choice.load : 0;
    // Steps up to this load join the front where they add slack
    for (; at < steps.size() && steps[at].first <= load; at++) {
      if (front.empty() || steps[at].second > front.back().second)
        front.push_back(steps[at]);
    }
    // An earlier choice with no more load and cuts and no less slack beats it
    if (!front.empty() && front.back().second >= choice.slack) continue;
    if (!front.empty() && front.back().first == load) front.pop_back();
    front.push_back({load, choice.slack});
    choices[kept++] = choice;
  }
  choices.resize(kept);
}

std::vector<double> wireDelays(const BufferedNet& net,
                               const BufferModel& buffer,
                               const sta::RiseFall* rf) {
  std::vector<bool> cut(net.nodes.size());
  for (int n : net.cuts) cut[n] = true;
  std::vector<double> below(net.nodes.size());  // load up to the next buffers
  for (int n = net.nodes.size() - 1; n > 0; n--) {
    below[n] += net.nodes[n].load;
    below[net.nodes[n].parent] += cut[n] ? buffer.load : below[n];
  }
  std::vector<double> delays(net.nodes.size());
  delays[0] = net.drive * (net.nodes[0].load + below[0]);
  for (size_t n = 1; n < delays.size(); n++) {
    const BufferedNet::Node& node = net.nodes[n];
    // A cut's near half drives the buffer, and its far half the wire below
    delays[n] = delays[node.parent] +
                (cut[n] ? node.ohms / 2 * (buffer.load + below[n]) +
                              buffer.delay[rf->index()]
                        : node.ohms * below[n]);
  }
  return delays;
}

// Gives each kept choice a step, which the choices built from it share
static void settle(std::vector<Choice>& choices,
                   std::vector<CutStep>& cut_steps) {
  for (Choice& choice : choices) {
    CutStep& step = choice.step;
    // With no cut of its own and cuts on one side at most, it shares that step
    if (step.node < 0 && (step.before < 0 || step.after < 0)) {
      step = {.before = std::max(step.before, step.after)};
    } else {
      cut_steps.push_back(step);
      step = {.before = static_cast<int>(cut_steps.size() - 1)};
    }
  }
}

// The driver's choices for the whole wire; new steps go in `cut_steps`
static std::vector<Choice> search(const BufferedNet& net,
                                  const std::vector<double>& required,
                                  const BufferModel& buffer, bool counted,
                                  size_t most_cuts, double least_slack,
                                  std::vector<CutStep>& cut_steps) {
  // Both edges are charged the slower one's delay
  const double buffer_delay = std::ranges::max(buffer.delay);
  std::vector<std::vector<Choice>> choices;
  for (size_t n = 0; n < net.nodes.size(); n++)
    choices.push_back(
        {{.load = net.nodes[n].load, .slack = required[n], .count = 0}});

  // Children come before parents; the lists keep their memory between nodes
  std::vector<Choice> above, buffered, joined;
  std::vector<size_t> ends;
  for (int n = net.nodes.size() - 1; n > 0; n--) {
    const BufferedNet::Node& node = net.nodes[n];
    above.clear();
    buffered.clear();
    // Freed once this node is done
    const std::vector<Choice> below = std::move(choices[n]);
    for (const Choice& choice : below) {
      // Uncut choices keep their order
      above.push_back(choice);
      above.back().slack -= node.ohms * choice.load;
      if (choice.count >= most_cuts) continue;
      const Choice cut{.load = buffer.load,
                       .slack = choice.slack -
                                node.ohms / 2 * (choice.load + buffer.load) -
                                buffer_delay,
                       .count = choice.count + 1,
                       .step = {.before = choice.step.before, .node = n}};
      // Cut choices all load the buffer, so the most slack per count stays
      if (buffered.empty() || (counted && buffered.back().count != cut.count))
        buffered.push_back(cut);
      else if (cut.slack > buffered.back().slack)
        buffered.back() = cut;
    }
    const size_t unbuffered = above.size();
    above.insert(above.end(), buffered.begin(), buffered.end());
    const bool wired = node.parent > 0 || net.drive > 0;
    prune(above, {unbuffered, above.size()}, wired, counted, least_slack);
    settle(above, cut_steps);
    std::vector<Choice>& parent = choices[node.parent];
    // A side with no choices leaves none at the driver
    if (above.empty() || parent.empty()) return {};

    // Each count of the outer side gives one sorted run, so it has fewer counts
    const bool by_parent = counted && parent.back().count - parent[0].count <=
                                          above.back().count - above[0].count;
    const std::vector<Choice>& outer = by_parent ? parent : above;
    const std::vector<Choice>& inner = by_parent ? above : parent;
    joined.clear();
    ends.clear();
    for (size_t i0 = 0, i1 = 0; i0 < outer.size(); i0 = i1) {
      while (i1 < outer.size() &&
             (!counted || outer[i1].count == outer[i0].count))
        i1++;
      for (size_t j0 = 0, j1 = 0; j0 < inner.size(); j0 = j1) {
        if (outer[i0].count + inner[j0].count > most_cuts)
          break;  // the inner side's later runs have more cuts
        while (j1 < inner.size() &&
               (!counted || inner[j1].count == inner[j0].count))
          j1++;
        // Runs rise in load and slack: pair each with the first as slack
        for (size_t i = i0, j = j0; i < i1 && j < j1;) {
          const Choice& x = outer[i];
          const Choice& y = inner[j];
          // `a` is the parent's on either side, so the cuts keep one order
          const Choice& a = by_parent ? x : y;
          const Choice& b = by_parent ? y : x;
          joined.push_back(
              {.load = a.load + b.load,
               .slack = std::min(a.slack, b.slack),
               .count = a.count + b.count,
               .step = {.before = a.step.before, .after = b.step.before}});
          i += x.slack <= y.slack;
          j += y.slack <= x.slack;
        }
      }
      ends.push_back(joined.size());
    }
    prune(joined, ends, wired, counted, least_slack);
    settle(joined, cut_steps);
    parent = joined;
  }
  // A port's driving cell is slowed by the load the cuts leave it
  for (Choice& choice : choices[0]) choice.slack -= net.drive * choice.load;
  std::erase_if(choices[0], [&](const Choice& choice) {
    return choice.slack < least_slack;
  });
  return std::move(choices[0]);
}

Option findCuts(const BufferedNet& net, const std::vector<double>& required,
                const BufferModel& buffer, double cell, double wanted) {
  std::vector<CutStep> cut_steps;
  // A count-blind pass keeps few choices, one with the most slack of any
  const Choice most = std::ranges::max(
      search(net, required, buffer, false, SIZE_MAX, -INFINITY, cut_steps), {},
      &Choice::slack);
  // No cuts if even the most slack misses `wanted`
  if (most.slack < wanted) return {.slack = most.slack};
  // Meet setup if any cuts can, else come within the allowance of the best
  double least_slack = std::min(0.0, most.slack - TIME_ROUNDING);
  // The critical delay is the earliest required time less the most slack
  if (most.slack < 0)
    least_slack -=
        ALLOWED_LOSS * (cell + std::ranges::min(required) - most.slack);
  // Slack only falls towards the driver, so passes drop choices under the floor
  // Fewer cuts keep fewer choices, so bounds of 0, 1, 3, 7, ... cuts come first
  std::vector<Choice> choices;
  for (size_t most_cuts = 0; choices.empty();
       most_cuts = std::min(2 * most_cuts + 1, most.count)) {
    cut_steps.clear();  // only the last pass's steps are read
    choices =
        search(net, required, buffer, true, most_cuts, least_slack, cut_steps);
  }

  // The fewest cuts, with the most slack for that many beyond rounding
  Choice best = choices[0];
  for (const Choice& choice : choices) {
    if (choice.count == best.count && choice.slack > best.slack + TIME_ROUNDING)
      best = choice;
  }
  // Unroll its steps, so each cut comes before the cuts below it
  Option option{.slack = best.slack};
  std::vector<int> todo{best.step.before};
  while (!todo.empty()) {
    const int step = todo.back();
    todo.pop_back();
    if (step < 0) continue;
    // A cut's step has no cuts after it, so its own cut comes first
    if (cut_steps[step].node >= 0) option.cuts.push_back(cut_steps[step].node);
    todo.push_back(cut_steps[step].before);
    todo.push_back(cut_steps[step].after);
  }
  return option;
}

// What the pin adds to the wire's load in the timer: the larger edge's
static float pinLoad(const sta::Scene* scene, const sta::Pin* pin) {
  float load = 0;
  for (const sta::RiseFall* rf : sta::RiseFall::range()) {
    float pin_cap = 0, wire_cap = 0, fanout = 0;
    scene->sdc()->pinCaps(pin, rf, scene, sta::MinMax::max(), pin_cap, wire_cap,
                          fanout);
    load = std::max(load, pin_cap + wire_cap);
  }
  return load;
}

// Instances that share their module, so that an edit to one is an edit to all
static std::unordered_set<const sta::Instance*> sharedInstances(
    const sta::Network* network) {
  std::unordered_set<const sta::Instance*> shared;
  std::unordered_map<const sta::Cell*, const sta::Instance*> first;
  sta::LeafInstanceIterator* leaves = network->leafInstanceIterator();
  while (leaves->hasNext()) {
    const sta::Instance* inst = network->parent(leaves->next());
    const sta::Instance* other =
        first.emplace(network->cell(inst), inst).first->second;
    if (other != inst) shared.insert({other, inst});
  }
  delete leaves;
  return shared;
}

// A new net in `inst` and the new port that joins it to `outer`
static sta::Net* punch(Silisizer* sta, sta::Instance* inst, sta::Net* outer,
                       bool output) {
  sta::NetworkReader* network = sta->networkReader();
  // The port goes on the module, which readNet checked has no other instance
  sta::Cell* cell = network->cell(inst);
  // `outer`'s name, with a number if the module has it already
  std::string name = network->name(outer);
  for (int i = 1; network->findPort(cell, name) || network->findNet(inst, name);
       i++)
    name = network->name(outer) + "_" + std::to_string(i);
  sta::Port* port = network->makePort(cell, name);
  network->setDirection(port, output ? sta::PortDirection::output()
                                     : sta::PortDirection::input());
  sta::Net* inner = sta->makeNet(name.c_str(), inst);
  sta->connectPin(inst, port, outer);
  network->makeTerm(network->findPin(inst, port), inner);
  return inner;
}

// The wire's net in the module that holds all its pins, `net` if it is there
static sta::Net* topNet(const sta::Network* network, const sta::Net* net) {
  sta::NetSet nets(network);
  network->connectedNets(net, &nets);
  for (const sta::Net* other : nets)
    if (!network->isInside(other, network->instance(net))) net = other;
  return const_cast<sta::Net*>(net);
}

// Unhooks emptied child nets from their ports; no wire or RC runs through them
static void unlink(Silisizer* sta, sta::Net* net, const sta::Instance* owner) {
  sta::NetworkReader* network = sta->networkReader();
  while (network->instance(net) != owner) {
    sta::NetPinIterator* pins = network->pinIterator(net);
    sta::NetTermIterator* terms = network->termIterator(net);
    sta::Pin* port = !pins->hasNext() && terms->hasNext()
                         ? network->pin(terms->next())
                         : nullptr;
    if (terms->hasNext()) port = nullptr;  // the wire goes on through the child
    delete pins;
    delete terms;
    if (!port) return;
    net = network->net(port);
    network->disconnectPin(port);
  }
}

BufferEditor::BufferEditor(Silisizer* sta, sta::LibertyCell* cell)
    : sta_(sta),
      network_(sta->network()),
      parasitics_(sta->cmdScene()->parasitics(sta::MinMax::max())),
      cell_(cell),
      shared_(sharedInstances(network_)) {
  cell->bufferPorts(input_, output_);
  model_.load = input_->capacitance();
  for (const sta::TimingArcSet* arcs : cell->timingArcSets(input_, output_)) {
    for (const sta::TimingArc* arc : arcs->arcs()) {
      // One delay per edge, at zero slew and load, exact for scalar tables
      float delay, slew;
      arc->gateModel(sta->cmdScene(), sta::MinMax::max())
          ->gateDelay(nullptr, 0, 0, delay, slew);
      model_.delay[arc->toEdge()->asRiseFall()->index()] = delay;
    }
  }
}

BufferedNet BufferEditor::readNet(sta::Vertex* driver) const {
  const sta::Parasitic* rc = parasitics_->findParasiticNetwork(driver->pin());
  sta::ParasiticNode* root =
      rc ? parasitics_->findParasiticNode(rc, driver->pin()) : nullptr;
  // Pin caps in the RC would count twice; a buffer could cut off another driver
  if (!root || parasitics_->includesPinCaps(rc) ||
      network_->drivers(parasitics_->net(rc))->size() > 1)
    return {};
  BufferedNet net{.net = topNet(network_, parasitics_->net(rc))};

  // Walk the tree out from the driver
  sta::ParasiticNodeResistorMap touching =
      parasitics_->parasiticNodeResistorMap(rc);
  std::vector<sta::ParasiticNode*> walk{root};
  std::unordered_map<const sta::ParasiticNode*, int> index{{root, 0}};
  net.nodes.emplace_back();
  int ports = 0;
  for (size_t n = 0; n < walk.size(); n++) {
    BufferedNet::Node& node = net.nodes[n];  // filled before pushes move it
    node.pin = parasitics_->pin(walk[n]);
    node.cap = parasitics_->nodeGndCap(walk[n]);
    node.load = node.cap + (node.pin ? pinLoad(sta_->cmdScene(), node.pin) : 0);
    ports += node.pin && network_->isTopLevelPort(node.pin);
    // A shared module can't get a buffer or port for one instance alone
    if (node.pin &&
        shared_.contains(network_->parent(network_->instance(node.pin))))
      return {};
    for (const sta::ParasiticResistor* resistor : touching[walk[n]]) {
      sta::ParasiticNode* to = parasitics_->otherNode(resistor, walk[n]);
      if (!index.emplace(to, walk.size()).second)  // the parent, or a loop
        continue;
      walk.push_back(to);
      net.nodes.push_back({.parent = static_cast<int>(n),
                           .resistor = parasitics_->id(resistor),
                           .ohms = parasitics_->value(resistor)});
    }
  }
  // Only one part can keep a port's net, and only a whole tree can be rebuilt
  if (ports > 1 || net.nodes.size() != parasitics_->nodes(rc).size() ||
      parasitics_->resistors(rc).size() + 1 != net.nodes.size())
    return {};

  const sta::Graph* graph = sta_->graph();
  sta::VertexOutEdgeIterator edges(driver, graph);
  while (edges.hasNext()) {
    sta::Edge* edge = edges.next();
    if (!edge->isWire()) continue;
    // A load off the tree can't be rebuilt; a buffer would revive a cut wire
    auto load =
        index.find(parasitics_->findParasiticNode(rc, edge->to(graph)->pin()));
    if (load == index.end() || sta_->cmdSdc()->isDisabledConstraint(edge))
      return {};
    net.loads.emplace_back(edge, load->second);
  }
  return net;
}

std::vector<sta::Instance*> BufferEditor::insert(const BufferedNet& net) {
  // Part 0 of the wire is the driver's; part i + 1 is what buffer i drives
  sta::Instance* parent = network_->instance(net.net);
  // The net itself, unless an earlier round cut it from another
  const sta::Net* spef_net = spef_nets_.emplace(net.net, net.net).first->second;
  std::vector<sta::Instance*> buffers;
  std::vector<sta::Net*> part_nets{net.net};
  std::vector<int> part(net.nodes.size());
  for (int n : net.cuts) {
    // A name no instance has, whose net name is free too
    std::string name;
    do name = "tbuf_" + std::to_string(next_name_++);
    while (network_->findChild(parent, name) ||
           network_->findNet(parent, name + "_net"));
    buffers.push_back(sta_->makeInstance(name.c_str(), cell_, parent));
    part_nets.push_back(sta_->makeNet((name + "_net").c_str(), parent));
    spef_nets_[part_nets.back()] = spef_net;
    part[n] = buffers.size();
  }
  // The net's total cap and resistance, to give each cut its share of the cap
  double cap = 0;
  double ohms = 0;
  for (size_t n = 0; n < part.size(); n++) {
    const BufferedNet::Node& node = net.nodes[n];
    if (!part[n]) part[n] = part[node.parent];
    if (node.pin && network_->isTopLevelPort(node.pin))  // a port keeps its net
      std::swap(part_nets[0], part_nets[part[n]]);
    cap += node.cap;
    ohms += node.ohms;
  }

  // The new RCs replace the old before pins move, which leaves none to patch.
  // OpenSTA looks each up under its highest net.
  std::vector<sta::Parasitic*> part_rcs;
  for (const sta::Net* part_net : part_nets)
    part_rcs.push_back(parasitics_->makeParasiticNetwork(
        network_->highestConnectedNet(part_net), false));
  std::vector<sta::ParasiticNode*> rc_nodes;
  // The net punched into each child for each net above it
  std::map<std::pair<sta::Instance*, sta::Net*>, sta::Net*> punched;
  // A child net caches its drivers as loads join, so the buffers drive first
  for (size_t i = 0; i < buffers.size(); i++)
    sta_->connectPin(buffers[i], output_, part_nets[i + 1]);
  for (size_t n = 0; n < part.size(); n++) {
    const BufferedNet::Node& node = net.nodes[n];
    sta::Net* part_net = part_nets[part[n]];
    // A pin moves to its part's new net, through new ports of modules above
    if (node.pin && part_net != net.net) {
      std::vector<sta::Instance*> path;
      for (sta::Instance* inst = network_->parent(network_->instance(node.pin));
           inst != parent; inst = network_->parent(inst))
        path.push_back(inst);
      sta::Net* to = part_net;
      for (auto inst = path.rbegin(); inst != path.rend(); inst++) {
        sta::Net*& inner = punched[{*inst, to}];
        if (!inner)
          inner = punch(sta_, *inst, to, network_->isDriver(node.pin));
        to = inner;
      }
      sta::Net* left = network_->net(node.pin);
      sta_->disconnectPin(const_cast<sta::Pin*>(node.pin));
      sta_->connectPin(network_->instance(node.pin), network_->port(node.pin),
                       to);
      unlink(sta_, left, parent);
    }
    sta::Parasitic* rc = part_rcs[part[n]];
    rc_nodes.push_back(
        node.pin ? parasitics_->ensureParasiticNode(rc, node.pin, network_)
                 : parasitics_->ensureParasiticNode(rc, part_net, n, network_));
    parasitics_->incrCap(rc_nodes[n], node.cap);
    // A cut segment is rebuilt below
    if (n > 0 && part[n] == part[node.parent])
      parasitics_->makeResistor(rc, node.resistor, node.ohms,
                                rc_nodes[node.parent], rc_nodes[n]);
  }

  // Each half of a cut segment becomes a pi model on its side of the buffer
  for (size_t i = 0; i < buffers.size(); i++) {
    const BufferedNet::Node& node = net.nodes[net.cuts[i]];
    const int above = part[node.parent];
    const int below = i + 1;
    sta_->connectPin(buffers[i], input_, part_nets[above]);
    // A segment an earlier round cut ends at that round's buffer
    const auto from = positions_.find(net.nodes[node.parent].pin);
    const auto to = positions_.find(node.pin);
    const double start = from == positions_.end() ? 0 : from->second;
    const double end = to == positions_.end() ? 1 : to->second;
    for (const sta::LibertyPort* port : {input_, output_})
      positions_[network_->findPin(buffers[i], port)] = (start + end) / 2;
    sta::ParasiticNode* near = rc_nodes[node.parent];
    sta::ParasiticNode* in = parasitics_->ensureParasiticNode(
        part_rcs[above], network_->findPin(buffers[i], input_), network_);
    sta::ParasiticNode* out = parasitics_->ensureParasiticNode(
        part_rcs[below], network_->findPin(buffers[i], output_), network_);
    sta::ParasiticNode* far = rc_nodes[net.cuts[i]];
    parasitics_->makeResistor(part_rcs[above], node.resistor, node.ohms / 2,
                              near, in);
    parasitics_->makeResistor(part_rcs[below], node.resistor, node.ohms / 2,
                              out, far);
    // A quarter of the segment's cap by resistance, up to what either end holds
    const float quarter_cap = std::min<double>({cap * node.ohms / ohms / 4,
                                                parasitics_->nodeGndCap(near),
                                                parasitics_->nodeGndCap(far)});
    // Each end gives it to the buffer pin it faces; they cancel at every load
    parasitics_->incrCap(near, -quarter_cap);
    parasitics_->incrCap(in, quarter_cap);
    parasitics_->incrCap(out, quarter_cap);
    parasitics_->incrCap(far, -quarter_cap);
  }
  return buffers;
}

// Drivers of nets with a -through edge or a constant a buffer would split off
static sta::PinSet constrainedDrivers(Silisizer* sta) {
  sta::PinSet drivers(sta->network());
  const sta::Sdc* sdc = sta->cmdSdc();
  for (const sta::ExceptionPath* exception : sdc->exceptions()) {
    if (!exception->thrus()) continue;
    for (sta::ExceptionThru* thru : *exception->thrus()) {
      if (thru->edges()) {
        for (const auto& [driver, load] : *thru->edges())
          drivers.insert(driver);
      }
    }
  }
  for (const sta::LogicValueMap* values :
       {&sdc->logicValues(), &sdc->caseLogicValues()}) {
    for (const auto& [pin, value] : *values) {
      if (const sta::PinSet* pin_drivers = sta->network()->drivers(pin))
        drivers.insert(pin_drivers->begin(), pin_drivers->end());
    }
  }
  return drivers;
}

// Plans cuts from the endpoints back, so each net sees what later nets gained
class BufferPlanner : public sta::RequiredVisitor {
 public:
  BufferPlanner(Silisizer* sta, const BufferEditor& editor)
      : sta::RequiredVisitor(sta),
        sta_(sta),
        editor_(editor),
        constrained_(constrainedDrivers(sta)) {}

  // Plans each late net, or with `trim`, plans each cut net with fewer buffers
  void walk(bool trim) {
    trim_ = trim;
    sta_->findRequireds();
    worst_ = sta::delayAsFloat(sta_->worstSlack(sta::MinMax::max()));
    late_slack_.clear();
    sta::VertexIterator vertices(graph_);
    while (vertices.hasNext()) {
      sta::Vertex* vertex = vertices.next();
      const double slack = worstSlack(vertex);
      if (slack < 0) late_slack_[vertex] = slack;
      // The trim also revisits walk 1's nets, which may no longer be late
      if (slack < 0 || nets_.contains(graph_->id(vertex)))
        search_->requiredIterator()->enqueue(vertex);
    }
    search_->requiredIterator()->visit(0, this);
  }

  void visit(sta::Vertex* vertex) override {
    findRequired(vertex);
    // A new plan changes the driver's required time
    if (vertex->isDriver(network_) && planNet(vertex)) findRequired(vertex);
  }

  const std::map<sta::VertexId, BufferedNet>& nets() const { return nets_; }

 private:
  // As the timer finds them, but the trim moves late endpoints' to arrivals
  void findRequired(sta::Vertex* vertex) {
    sta::RequiredVisitor::visit(vertex);
    const double slack = trim_ ? worstSlack(vertex) : 0;
    if (slack >= 0 || !search_->isEndpoint(vertex)) return;
    // Holding walk 1's arrivals keeps the trim from buying slack with buffers
    sta::VertexPathIterator paths = latePaths(vertex);
    while (paths.hasNext()) {
      sta::Path* path = paths.next();
      if (path->slack(this) < 0)
        path->setRequired(sta::delayAsFloat(path->required()) - slack +
                          TIME_ROUNDING);
    }
    search_->requiredIterator()->enqueueFanin(vertex);
  }

  sta::VertexPathIterator latePaths(sta::Vertex* vertex) const {
    return sta::VertexPathIterator(vertex, sta_->cmdScene(), sta::MinMax::max(),
                                   nullptr, this);
  }

  double worstSlack(sta::Vertex* vertex) const {
    double worst = INFINITY;
    sta::VertexPathIterator paths = latePaths(vertex);
    while (paths.hasNext())
      worst =
          std::min<double>(worst, sta::delayAsFloat(paths.next()->slack(this)));
    return worst;
  }

  // The driving cell's slowest delay
  double cellDelay(sta::Vertex* driver, sta::DcalcAPIndex late) const {
    double cell = 0;
    sta::VertexInEdgeIterator edges(driver, graph_);
    while (edges.hasNext()) {
      const sta::Edge* edge = edges.next();
      for (const sta::TimingArc* arc : edge->timingArcSet()->arcs())
        cell = std::max<double>(
            cell, sta::delayAsFloat(graph_->arcDelay(edge, arc, late)));
    }
    return cell;
  }

  // Finds a port net's drive, and returns each load's delay now, before cuts
  std::vector<double> portDelays(BufferedNet& net,
                                 sta::DcalcAPIndex late) const {
    std::vector<double> delays =
        wireDelays(net, editor_.model(), sta::RiseFall::fall());
    // The timer takes a step's midpoint, ln 2 of the wire's Elmore delay, and
    // adds the load's delay in the port's driving cell
    for (double& delay : delays) delay *= std::numbers::ln2;
    double cell = INFINITY;
    for (const auto& [edge, n] : net.loads) {
      for (const sta::RiseFall* rf : sta::RiseFall::range())
        cell = std::min(
            cell, sta::delayAsFloat(graph_->wireArcDelay(edge, rf, late)) -
                      delays[n]);
    }
    for (double& delay : delays) delay += cell;
    double load = 0;
    for (const BufferedNet::Node& node : net.nodes) load += node.load;
    if (cell > TIME_ROUNDING) net.drive = cell / load;
    return delays;
  }

  // Choose a net's cuts. False if they stay as they are.
  bool planNet(sta::Vertex* driver) {
    // The slack the cuts must reach: the net's own in walk 1, setup in the trim
    const double wanted = trim_ ? 0 : worstSlack(driver);
    const sta::VertexId id = graph_->id(driver);
    // Walk 1 reads each late data net; the trim revisits them
    if (wanted < 0 && !sta_->isClock(driver->pin(), sta_->cmdMode()) &&
        !constrained_.contains(driver->pin()))
      nets_[id] = editor_.readNet(driver);
    const auto found = nets_.find(id);
    if (found == nets_.end()) return false;
    BufferedNet& net = found->second;
    if (trim_ ? net.cuts.empty() : net.nodes.empty()) return false;

    const sta::DcalcAPIndex late =
        sta_->cmdScene()->dcalcAnalysisPtIndex(sta::MinMax::max());
    const double cell = cellDelay(driver, late);
    // The trim may slow a net outside the worst band by a share of its delay
    double loss = TIME_ROUNDING;
    if (trim_ && late_slack_[driver] > worst_ * (1 - WORST_BAND))
      loss += ALLOWED_LOSS *
              (cell + std::ranges::max(wireDelays(net, editor_.model(),
                                                  sta::RiseFall::fall())));
    // For a port, only the delay that its wire and drive account for
    std::vector<double> known(net.nodes.size(), INFINITY);
    if (!trim_ && network_->isTopLevelPort(driver->pin()))
      known = portDelays(net, late);
    // The time each load allows after the signal leaves the driver
    std::vector<double> required(net.nodes.size(), INFINITY);
    for (const auto& [edge, n] : net.loads) {
      sta::Vertex* load = edge->to(graph_);
      sta::VertexPathIterator paths = latePaths(load);
      while (paths.hasNext()) {
        const sta::Path* path = paths.next();
        const double delay = sta::delayAsFloat(
            graph_->wireArcDelay(edge, path->transition(this), late));
        const double time =
            sta::delayAsFloat(path->slack(this)) + std::min(delay, known[n]);
        required[n] = std::min(required[n], time);
      }
      // A late load may lose the allowance plus what later nets lost
      if (trim_ && late_slack_.contains(load))
        required[n] += loss - std::min(worstSlack(load), 0.0);
    }
    const Option best = findCuts(net, required, editor_.model(), cell, wanted);
    // The slower edge can rate walk 1's cuts short; the trim keeps them then
    if (best.slack < wanted || best.cuts == net.cuts ||
        (trim_ && best.cuts.size() > net.cuts.size()))
      return false;
    net.cuts = best.cuts;
    // Cell delays are held fixed, so setting the new wire delays is enough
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
  // By driver id, which orders the buffers' names
  std::map<sta::VertexId, BufferedNet> nets_;
  // Late pins' slacks before the walk
  std::unordered_map<const sta::Vertex*, double> late_slack_;
  double worst_ = 0;
  bool trim_ = false;
};

// Buffers failing data nets in rounds and lists each in inserted_buffers.tsv
int Silisizer::insertBuffers(const char* workdir, const char* cell_name) {
  sta::Network* network = this->network();
  sta::LibertyCell* cell = network->findLibertyCell(cell_name);
  if (!cell || !cell->isBuffer()) {
    std::cerr << "insert_buffers: no buffer cell " << cell_name << std::endl;
    return -1;
  }
  BufferEditor editor(this, cell);
  if (std::isnan(editor.model().delay[0]) ||
      std::isnan(editor.model().delay[1])) {
    std::cerr << "insert_buffers: " << cell_name
              << " lacks a rise or fall delay" << std::endl;
    return -1;
  }

  const std::string data_dir = std::string(workdir) + "/data";
  const std::string path = data_dir + "/inserted_buffers.tsv";
  std::error_code ec;
  std::filesystem::create_directories(data_dir, ec);
  std::ofstream file(path);
  if (!file) {
    std::cerr << "insert_buffers: cannot write " << path << std::endl;
    return -1;
  }
  file << "Module\tInstance\tCell\tNet\tResistor\tPosition\tWire\n";

  // The planner copies the timer's state, so the graph must exist first
  ensureClkNetwork(cmdMode());
  int count = 0;
  int last_count;
  // A round cuts a segment once, so the next can cut the halves
  do {
    last_count = count;
    BufferPlanner planner(this, editor);
    // Plan each late net's cuts, then trim each cut net to the fewest buffers
    planner.walk(false);
    planner.walk(true);

    for (const auto& [driver, net] : planner.nets()) {
      if (net.cuts.empty()) continue;
      const std::vector<sta::Instance*> buffers = editor.insert(net);
      const sta::Net* spef_net = editor.spefNet(net.net);
      for (size_t i = 0; i < buffers.size(); i++) {
        file << reverseOpenSTANaming(
                    network->cellName(network->parent(buffers[i])))
             << "\t" << network->name(buffers[i]) << "\t" << cell->name()
             << "\t" << network->pathName(spef_net) << "\t"
             << net.nodes[net.cuts[i]].resistor << "\t"
             << editor.position(buffers[i]) << "\t"
             << network->pathName(network->highestConnectedNet(spef_net))
             << "\n";
      }
      count += buffers.size();
    }
    // The timer still has the plan's delays, arrivals and required times
    delaysInvalid();
  } while (count > last_count);
  std::cout << "Inserted " << count << " buffers" << std::endl;
  file.close();
  if (file.fail()) {
    std::cerr << "insert_buffers: cannot write " << path << std::endl;
    return -1;
  }
  return count;
}

}  // namespace silisizer
