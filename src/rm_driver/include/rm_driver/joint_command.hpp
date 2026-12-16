// Copyright (c) 2024 Shanghai Artificial Intelligence Laboratory
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
// THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
// THE SOFTWARE.

#pragma once

#include <cstddef>
#include <vector>

namespace rm_driver
{

// Copy only the configured axes. Older MoveJ clients may pad six-axis commands.
template<std::size_t N>
bool copy_joint_command(
  const std::vector<float> & values, int dof, int configured_dof,
  double scale, float (& target)[N])
{
  if ((dof != 6 && dof != 7) || dof != configured_dof) {
    return false;
  }
  const auto count = static_cast<std::size_t>(dof);
  if (count > N || values.size() < count) {
    return false;
  }
  for (std::size_t i = 0; i < count; ++i) {
    target[i] = values[i] * scale;
  }
  return true;
}

template<std::size_t N>
bool set_force_position_joints(
  int flag, const std::vector<float> & degrees,
  int configured_dof, float (& target)[N])
{
  if (flag == 1) {  // Cartesian pose mode does not consume joints.
    return true;
  }
  return flag == 0 && degrees.size() == static_cast<std::size_t>(configured_dof) &&
         copy_joint_command(degrees, configured_dof, configured_dof, 1.0f, target);
}

}  // namespace rm_driver
