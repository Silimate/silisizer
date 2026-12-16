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
  std::mt19937 random(1);
  int met = 0;
  for (int tree = 0; tree < 2000; tree++) {
    std::vector<double> required;
    BufferedNet net = randomTree(random, required);
    double best = -1;
    double best_fewest = -1;
    size_t fewest = net.nodes.size();
    for (int choice = 0; choice < 1 << (net.nodes.size() - 1); choice++) {
      net.cuts = cutsOf(net, choice);
      if (cutsAJoin(net))
        continue;
      const double slack = worstSlack(net, required, buffer);
      best = std::max(best, slack);
      if (slack >= 0 && net.cuts.size() < fewest) {
        fewest = net.cuts.size();
        best_fewest = slack;
      } else if (net.cuts.size() == fewest) {
        best_fewest = std::max(best_fewest, slack);
      }
    }
    net.cuts = findCuts(net, required, buffer).cuts;
    const double slack = worstSlack(net, required, buffer);
    const std::string name = "tree " + std::to_string(tree);
    check(!cutsAJoin(net), name + ": a join is cut");
    if (best >= 0) {
      met++;
      check(net.cuts.size() == fewest, name + ": fewest buffers");
      check(std::abs(slack - best_fewest) < TIME_ROUNDING, name + ": most slack for that many");
    } else {
      check(std::abs(slack - best) < TIME_ROUNDING, name + ": best slack");
    }
  }
  check(met > 200 && met < 1800, "trees should cover both outcomes");
}

// A star where a cut helps every branch, so the driver keeps more options than MAX_OPTIONS
static void testManyBranches() {
  BufferedNet net;
  net.nodes.push_back({.load = 1e-15f});
  for (int i = 0; i < 1000; i++)
    net.nodes.push_back({.load = (2 + i * 0.01f) * 1e-15f, .ohms = 30000});
  const std::vector<double> required(net.nodes.size(), 0);
  const BufferModel buffer{.delay = {10e-12, 11e-12}, .load = 5e-16};
  // The slowest branch is best cut, and so is every branch slower uncut than it is then
  const BufferedNet::Node& last = net.nodes.back();
  const double best = -(last.ohms / 2 * (last.load + buffer.load) + 11e-12);
  size_t cuts = 0;
  for (const BufferedNet::Node& node : net.nodes)
    cuts += node.ohms * node.load > -best;
  const Option option = findCuts(net, required, buffer);
  check(std::abs(option.slack - best) < TIME_ROUNDING, "many branches: the best slack");
  check(option.cuts.size() == cuts, "many branches: the fewest buffers for it");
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
