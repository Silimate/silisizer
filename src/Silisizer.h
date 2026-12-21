// Silisizer: resize operator-level cells to resolve timing violations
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

#include <string>

#include "sta/Sta.hh"

namespace silisizer {

class Silisizer : public sta::Sta {
 public:
  ~Silisizer() {}
  int silisize(const char *workdir,
               bool upsize_all = false,
               bool stop_on_wns_stall = false,
               bool upsize_least = false);
  // The number of buffers inserted, or -1 on failure
  int insertBuffers(const char *workdir, const char *cell_name);
};

std::string reverseOpenSTANaming(std::string cellname);

void dumpIcgJson(const char *path);

}  // namespace silisizer
