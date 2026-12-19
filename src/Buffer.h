// Buffer: find where a placed net needs buffers, and put them in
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
#include <string>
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
    float cap;            // the wire's
    float load;           // the wire's and the pin's
    int parent;           // the next node towards the driver
    uint32_t resistor;    // the segment to the parent
    float ohms;
  };

  sta::Net* net = nullptr;
  std::vector<Node> nodes;                        // the driver first, parents before children
  std::vector<std::pair<sta::Edge*, int>> loads;  // the driver's edge to each, and its node
  std::vector<int> cuts;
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
// with the most slack, or the cuts that miss by least.
Option findCuts(const BufferedNet& net, const std::vector<double>& required,
                const BufferModel& buffer);

// Reads nets and puts buffers of one cell on them.
class BufferEditor {
 public:
  BufferEditor(Silisizer* sta, sta::LibertyCell* cell);

  // No nodes if the net has no wire, a wire that misses a pin, or several top-level ports: only one
  // part can keep the net.
  BufferedNet readNet(sta::Vertex* driver) const;
  const BufferModel& model() const { return model_; }
  // Returns the buffer at each cut. The caller invalidates the timing.
  std::vector<sta::Instance*> insert(const BufferedNet& net);

 private:
  float pinLoad(const sta::Pin* pin) const;
  std::string newBufferName(const sta::Instance* parent);

  Silisizer* sta_;
  sta::Network* network_;
  sta::Parasitics* parasitics_;
  sta::LibertyCell* cell_;
  sta::LibertyPort* input_ = nullptr;
  sta::LibertyPort* output_ = nullptr;
  BufferModel model_;
  int next_name_ = 0;
};

}  // namespace silisizer
