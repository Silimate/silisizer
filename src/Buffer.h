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
#include <utility>
#include <vector>

#include "Silisizer.h"
#include "sta/Transition.hh"

namespace silisizer {

// The timer's times are single precision, good to about this at 10 ns
const double TIME_ROUNDING = 1e-15;

// A net's wire as an RC tree, and where buffers cut it. A cut is named by a node: its buffer goes
// halfway along the segment to the node from its parent.
struct BufferedNet {
  struct Node {
    const sta::Pin* pin;  // null where the wire only branches
    float cap;            // the wire's ground cap here
    float load;           // cap plus the pin's load
    int parent;           // the next node towards the driver
    uint32_t resistor;    // the SPEF id of the segment to the parent
    float ohms;           // and its resistance
  };

  sta::Net* net = nullptr;
  std::vector<Node> nodes;                        // the driver first, parents before children
  std::vector<std::pair<sta::Edge*, int>> loads;  // the driver's edge to each, and its node
  std::vector<int> cuts;                          // each before the cuts below it
};

// What a buffer adds: the delay of each output edge, and its input's load on the wire before it
struct BufferModel {
  std::array<double, sta::RiseFall::index_count> delay;
  double load;
};

// One way to buffer the wire below a node, as the wire above it sees it
struct Option {
  double load;
  double slack;
  std::vector<int> cuts;
};

// The delay of one edge from the driver to each node, through the net's buffers.
std::vector<double> wireDelays(const BufferedNet& net, const BufferModel& buffer,
                               const sta::RiseFall* rf);

// The fewest cuts that get a signal to each node by its required time after it leaves the driver,
// with the most slack for that many. If no cuts do, the fewest that miss by no more than the most
// slack less 1% of `cell`, the driver's delay, and of the delay to the critical load. No cuts, with
// the most slack any give, if that is less than `wanted`.
Option findCuts(const BufferedNet& net, const std::vector<double>& required,
                const BufferModel& buffer, double cell, double wanted = -INFINITY);

// Reads nets and puts buffers of one cell on them.
class BufferEditor {
 public:
  BufferEditor(Silisizer* sta, sta::LibertyCell* cell);

  // No nodes unless the net can be split and rebuilt: one driver, at most one top-level port, an RC
  // tree that reaches every pin, without pin caps, and no disabled wire.
  BufferedNet readNet(sta::Vertex* driver) const;
  const BufferModel& model() const { return model_; }
  // Returns the buffer at each cut. The caller invalidates the timing.
  std::vector<sta::Instance*> insert(const BufferedNet& net);

 private:
  float pinLoad(const sta::Pin* pin) const;

  Silisizer* sta_;
  sta::Network* network_;
  sta::Parasitics* parasitics_;
  sta::LibertyCell* cell_;
  sta::LibertyPort* input_ = nullptr;
  sta::LibertyPort* output_ = nullptr;
  BufferModel model_{.delay = {NAN, NAN}};  // an edge the cell has no arc for stays NaN
  int next_name_ = 0;
};

}  // namespace silisizer
