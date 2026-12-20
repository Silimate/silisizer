// test_buffers: check the buffer search against every choice of cuts, and its delays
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

#include <algorithm>
#include <cmath>
#include <iostream>
#include <random>
#include <string>
#include <vector>

#include <tcl.h>

#include "Buffer.h"
#include "sta/Graph.hh"
#include "sta/Network.hh"
#include "sta/Parasitics.hh"
#include "sta/Scene.hh"
#include "sta/StaMain.hh"

using namespace silisizer;

extern "C" int Sta_Init(Tcl_Interp* interp);
namespace sta {
extern const char* tcl_inits[];
}

static int failures = 0;

static void check(bool passed, const std::string& what) {
  if (!passed) {
    std::cout << "FAIL: " << what << std::endl;
    failures++;
  }
}

// The set of cuts numbered `choice`, one bit for each segment.
static std::vector<int> cutsOf(const BufferedNet& net, int choice) {
  std::vector<int> cuts;
  for (size_t n = 1; n < net.nodes.size(); n++) {
    if (choice >> (n - 1) & 1)
      cuts.push_back(n);
  }
  return cuts;
}

static double worstSlack(const BufferedNet& net, const std::vector<double>& required,
                         const BufferModel& buffer) {
  const std::vector<double> delays = wireDelays(net, buffer, sta::RiseFall::fall());
  double worst = INFINITY;
  for (size_t n = 0; n < delays.size(); n++)
    worst = std::min(worst, required[n] - delays[n]);
  return worst;
}

static bool cutsAJoin(const BufferedNet& net) {
  for (int n : net.cuts) {
    if (net.nodes[n].ohms < 1)
      return true;
  }
  return false;
}

// A made-up tree of up to 9 segments, some of them joins with no length that must not be cut.
static BufferedNet randomTree(std::mt19937& random, std::vector<double>& required) {
  BufferedNet net;
  const int count = 2 + random() % 9;
  for (int n = 0; n < count; n++) {
    const int parent = n ? static_cast<int>(random() % n) : 0;
    const bool load = n % 2;
    const float cap = (1 + random() % 20) * 1e-15f;
    net.nodes.push_back({.load = cap + (load ? 5e-16f : 0),
                         .parent = parent,
                         .ohms = 500.0f * (random() % 9) + 0.001f});
    required.push_back(load ? (random() % 300) * 1e-12 : INFINITY);
  }
  return net;
}

static void testSearch() {
  const BufferModel buffer{.delay = {10e-12, 11e-12}, .load = 5e-16};
  const double cell = 50e-12;
  std::mt19937 random(1);
  int met = 0;
  int relaxed = 0;
  for (int tree = 0; tree < 2000; tree++) {
    std::vector<double> required;
    BufferedNet net = randomTree(random, required);
    std::vector<std::vector<int>> choices;  // every set of cuts that leaves the joins whole
    std::vector<double> slacks;
    for (int choice = 0; choice < 1 << (net.nodes.size() - 1); choice++) {
      net.cuts = cutsOf(net, choice);
      if (cutsAJoin(net))
        continue;
      choices.push_back(net.cuts);
      slacks.push_back(worstSlack(net, required, buffer));
    }
    const double best = std::ranges::max(slacks);
    // The least slack to keep: setup or, if no cuts meet it, the best slack less 1% of the cell's
    // delay and of the critical path's, the earliest required time less that slack
    double floor = std::min(0.0, best - TIME_ROUNDING);
    if (best < 0)
      floor -= 0.01 * (cell + std::ranges::min(required) - best);
    size_t best_cuts = net.nodes.size();  // the fewest cuts that give the best slack
    size_t fewest = net.nodes.size();
    double most = -INFINITY;
    for (size_t i = 0; i < choices.size(); i++) {
      if (slacks[i] >= best - TIME_ROUNDING)
        best_cuts = std::min(best_cuts, choices[i].size());
      if (slacks[i] < floor)
        continue;
      if (choices[i].size() < fewest)
        most = -INFINITY;
      fewest = std::min(fewest, choices[i].size());
      if (choices[i].size() == fewest)
        most = std::max(most, slacks[i]);
    }
    net.cuts = findCuts(net, required, buffer, cell).cuts;
    const double slack = worstSlack(net, required, buffer);
    const std::string name = "tree " + std::to_string(tree);
    check(!cutsAJoin(net), name + ": a join is cut");
    check(net.cuts.size() == fewest, name + ": fewest buffers to keep that slack");
    check(std::abs(slack - most) < TIME_ROUNDING, name + ": most slack for that many");
    met += best >= 0;
    relaxed += best < 0 && net.cuts.size() < best_cuts;
  }
  check(met > 200 && met < 1800, "trees should cover both outcomes");
  check(relaxed > 40, "trees should save buffers with the allowance");
}

// A star where a cut helps every branch, so the driver keeps a choice for every count
static void testManyBranches() {
  BufferedNet net;
  net.nodes.push_back({.load = 1e-15f});
  for (int i = 0; i < 1000; i++)
    net.nodes.push_back({.load = (2 + i * 0.01f) * 1e-15f, .ohms = 30000});
  const std::vector<double> required(net.nodes.size(), 0);
  const BufferModel buffer{.delay = {10e-12, 11e-12}, .load = 5e-16};
  const double cell = 100e-12;
  // The slowest branch is best cut, and with every load required at 0 the allowance is 1% of its
  // delay and the cell's
  const BufferedNet::Node& last = net.nodes.back();
  const double best = -(last.ohms / 2 * (last.load + buffer.load) + 11e-12);
  const double least = best - 0.01 * (cell - best);
  // Every branch slower uncut than that is cut, and the slowest left uncut sets the slack
  size_t cuts = 0;
  double slack = best;
  for (const BufferedNet::Node& node : net.nodes) {
    const double delay = static_cast<double>(node.ohms) * node.load;
    if (delay > -least)
      cuts++;
    else
      slack = std::min(slack, -delay);
  }
  const Option option = findCuts(net, required, buffer, cell);
  check(std::abs(option.slack - slack) < TIME_ROUNDING, "many branches: the slack");
  check(option.cuts.size() == cuts, "many branches: the fewest buffers within the allowance");
}

// A cut on a wire whose cap is not spread with its resistance must leave no node cap negative.
static void testCutCaps(Silisizer* sta) {
  check(Tcl_Eval(sta->tclInterp(), "sta::clear_sta; load_design weak.v weak.spef 100") == TCL_OK,
        "load weak.v");
  sta->updateTiming(false);
  BufferEditor editor(sta, sta->network()->findLibertyCell("BUF"));
  BufferedNet net = editor.readNet(sta->graph()->pinDrvrVertex(sta->network()->findPin("u1/Y")));
  for (size_t n = 1; n < net.nodes.size(); n++) {
    if (net.nodes[n].resistor == 2)
      net.cuts = {static_cast<int>(n)};
  }
  editor.insert(net);
  sta::Parasitics* parasitics = sta->cmdScene()->parasitics(sta::MinMax::max());
  for (const char* pin : {"u1/Y", "u2/A"}) {
    const sta::Parasitic* rc = parasitics->findParasiticNetwork(sta->network()->findPin(pin));
    for (const sta::ParasiticNode* node : parasitics->nodes(rc))
      check(parasitics->nodeGndCap(node) >= 0, std::string("node caps on the net of ") + pin);
  }
}

// Try every set of cuts on a net, and check the delay to each load with it.
static void testDelays(Silisizer* sta, const char* driver) {
  for (int choice = 1;; choice++) {
    check(Tcl_Eval(sta->tclInterp(), "sta::clear_sta; load_design top.v top.spef 150") == TCL_OK,
          "load the design");
    sta->updateTiming(false);
    BufferEditor editor(sta, sta->network()->findLibertyCell("BUF"));
    const sta::Pin* pin = sta->network()->findPin(driver);
    BufferedNet net = editor.readNet(sta->graph()->pinDrvrVertex(pin));
    check(!net.nodes.empty(), "read the wire from " + std::string(driver));
    if (choice >= 1 << (net.nodes.size() - 1))
      break;
    net.cuts = cutsOf(net, choice);
    editor.insert(net);
    sta->delaysInvalid();
    for (const sta::RiseFall* rf : sta::RiseFall::range()) {
      const std::vector<double> delays = wireDelays(net, editor.model(), rf);
      for (const auto& [edge, n] : net.loads) {
        const double delay =
            sta->arrival(net.nodes[n].pin, rf->asRiseFallBoth(), sta::MinMax::max()) -
            sta->arrival(pin, rf->asRiseFallBoth(), sta::MinMax::max());
        check(std::abs(delay - delays[n]) < TIME_ROUNDING,
              std::string(driver) + " cuts " + std::to_string(choice) + ": delay to a load");
      }
    }
  }
}

int main() {
  testSearch();
  testManyBranches();

  Silisizer* sta = new Silisizer();
  sta::initSta();
  sta::Sta::setSta(sta);
  sta->makeComponents();
  Tcl_Interp* interp = Tcl_CreateInterp();
  Tcl_Init(interp);
  Sta_Init(interp);
  sta->setTclInterp(interp);
  sta::evalTclInit(interp, sta::tcl_inits);
  if (Tcl_Eval(interp, "namespace import sta::*; source load.tcl;"
                       "load_design top.v top.spef 150") != TCL_OK) {
    std::cout << "FAIL: " << Tcl_GetStringResult(interp) << std::endl;
    return 1;
  }
  testDelays(sta, "r1/Q");
  testDelays(sta, "c/u1/Y");
  testCutCaps(sta);

  std::cout << "BUFFERS_TEST: " << (failures ? "FAIL" : "PASS") << std::endl;
  return failures ? 1 : 0;
}
