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

#pragma once

#include <array>
#include <cmath>
#include <cstdint>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "Silisizer.h"
#include "sta/Network.hh"
#include "sta/Transition.hh"

namespace silisizer {

// The timer's times are single precision, good to about this at 10 ns
const double TIME_ROUNDING = 1e-15;

// A net's RC tree; a cut at a node puts a buffer halfway to its parent
struct BufferedNet {
  struct Node {
    const sta::Pin* pin;  // null where the wire only branches
    float cap;            // the wire's ground cap here
    float load;           // cap plus the pin's load
    int parent;           // the next node towards the driver
    uint32_t resistor;    // the SPEF id of the segment to the parent
    float ohms;           // and its resistance
  };

  sta::Net* net = nullptr;  // in the module that holds every pin
  std::vector<Node> nodes;  // the driver first, parents before children
  double drive = 0;  // the ohms of a port's driving cell, before the wire
  // The driver's wire edge to each load, and the load's node
  std::vector<std::pair<sta::Edge*, int>> loads;
  std::vector<int> cuts;  // each before the cuts below it
};

// A buffer's delay on each output edge, and its input's load on the wire
struct BufferModel {
  std::array<double, sta::RiseFall::index_count> delay;
  double load;
};

// The cuts chosen for a net, each before the cuts below it, and their slack
struct Option {
  double slack;
  std::vector<int> cuts;
};

// One edge's delay from the driver to each node, through the net's buffers
std::vector<double> wireDelays(const BufferedNet& net,
                               const BufferModel& buffer,
                               const sta::RiseFall* rf);

// The fewest cuts that meet `required`, else within the allowance of the best
Option findCuts(const BufferedNet& net, const std::vector<double>& required,
                const BufferModel& buffer, double cell,
                double wanted = -INFINITY);

// Reads nets and puts buffers of one cell on them.
class BufferEditor {
 public:
  BufferEditor(Silisizer* sta, sta::LibertyCell* cell);

  // The driver's net as a tree, with no nodes if it cannot be split and rebuilt
  BufferedNet readNet(sta::Vertex* driver) const;
  const BufferModel& model() const { return model_; }
  // Returns the buffer at each cut. The caller invalidates the timing.
  std::vector<sta::Instance*> insert(const BufferedNet& net);
  // The SPEF net that a net insert has cut is a piece of
  const sta::Net* spefNet(const sta::Net* net) const {
    return spef_nets_.at(net);
  }
  // How far along its SPEF segment a buffer is, 0 at the driver's end to 1
  double position(const sta::Instance* buffer) const {
    return positions_.at(network_->findPin(buffer, input_));
  }

 private:
  Silisizer* sta_;
  sta::Network* network_;
  sta::Parasitics* parasitics_;
  sta::LibertyCell* cell_;
  const std::unordered_set<const sta::Instance*> shared_;
  sta::LibertyPort* input_ = nullptr;
  sta::LibertyPort* output_ = nullptr;
  BufferModel model_{.delay = {NAN, NAN}};  // NaN on an edge with no arc
  int next_name_ = 0;
  std::unordered_map<const sta::Net*, const sta::Net*> spef_nets_;
  std::unordered_map<const sta::Pin*, double> positions_;  // by buffer pin
};

}  // namespace silisizer
