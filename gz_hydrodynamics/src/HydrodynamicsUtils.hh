/*
 * Copyright (C) 2026 Open Source Robotics Foundation
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *
 */
#ifndef GZ_SIM_SYSTEMS_HYDRODYNAMICS_UTILS_HH_
#define GZ_SIM_SYSTEMS_HYDRODYNAMICS_UTILS_HH_

#include <algorithm>
#include <cmath>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

#include <Eigen/Eigen>

#include "gz/sim/config.hh"

namespace gz
{
namespace sim
{
inline namespace GZ_SIM_VERSION_NAMESPACE {
// Leaf namespace renamed from `systems` so this plugin's registered alias
// does not collide with gz-sim's own when both libraries are on
// GZ_SIM_SYSTEM_PLUGIN_PATH.
namespace maritime
{
namespace hydrodynamics
{
  /// \brief Build the added-mass Coriolis matrix C_A per
  /// Fossen (2011) Theorem 6.2, eq 6.43.
  ///
  /// Uses only diagonal elements of _Ma. The returned matrix is
  /// skew-symmetric: C + C^T = 0. The Fossen sign convention is that
  /// diagonal elements of _Ma are negative (e.g. X_u_dot < 0).
  ///
  /// \param[in] _Ma 6x6 added mass matrix
  /// \param[in] _state 6x1 body-frame velocity [u,v,w,p,q,r]
  /// \return 6x6 matrix C_A (skew-symmetric)
  inline Eigen::Matrix<double, 6, 6> buildCoriolisMatrix(
    const Eigen::Matrix<double, 6, 6> &_Ma,
    const Eigen::Matrix<double, 6, 1> &_state)
  {
    Eigen::Matrix<double, 6, 6> Cmat =
      Eigen::Matrix<double, 6, 6>::Zero();

    Cmat(0, 4) = - _Ma(2, 2) * _state(2);
    Cmat(0, 5) =   _Ma(1, 1) * _state(1);
    Cmat(1, 3) =   _Ma(2, 2) * _state(2);
    Cmat(1, 5) = - _Ma(0, 0) * _state(0);
    Cmat(2, 3) = - _Ma(1, 1) * _state(1);
    Cmat(2, 4) =   _Ma(0, 0) * _state(0);
    Cmat(3, 1) = - _Ma(2, 2) * _state(2);
    Cmat(3, 2) =   _Ma(1, 1) * _state(1);
    Cmat(3, 4) = - _Ma(5, 5) * _state(5);
    Cmat(3, 5) =   _Ma(4, 4) * _state(4);
    Cmat(4, 0) =   _Ma(2, 2) * _state(2);
    Cmat(4, 2) = - _Ma(0, 0) * _state(0);
    Cmat(4, 3) =   _Ma(5, 5) * _state(5);
    Cmat(4, 5) = - _Ma(3, 3) * _state(3);
    Cmat(5, 0) = - _Ma(1, 1) * _state(1);
    Cmat(5, 1) =   _Ma(0, 0) * _state(0);
    Cmat(5, 3) = - _Ma(4, 4) * _state(4);
    Cmat(5, 4) =   _Ma(3, 3) * _state(3);

    return Cmat;
  }

  /// \brief Build the hydrodynamic damping matrix from linear and
  /// quadratic stability derivatives.
  ///
  /// For each (i,j) entry the coefficient is:
  ///   D(i,j) = -linear[i*6+j]
  ///            - sum_k( quadAbs[i*36+j*6+k] * |state(k)| )
  ///            - sum_k( quad[i*36+j*6+k] * state(k) )
  ///
  /// The damping force is then D * state.
  ///
  /// \param[in] _linearTerms 36-element array of linear damping coefficients
  /// \param[in] _quadAbsDerivs 216-element array of |v|-quadratic damping
  /// \param[in] _quadDerivs 216-element array of v-quadratic damping
  /// \param[in] _state 6x1 body-frame velocity [u,v,w,p,q,r]
  /// \return 6x6 damping matrix D
  inline Eigen::Matrix<double, 6, 6> buildDampingMatrix(
    const double (&_linearTerms)[36],
    const double (&_quadAbsDerivs)[216],
    const double (&_quadDerivs)[216],
    const Eigen::Matrix<double, 6, 1> &_state)
  {
    Eigen::Matrix<double, 6, 6> Dmat =
      Eigen::Matrix<double, 6, 6>::Zero();

    for (int i = 0; i < 6; i++)
    {
      for (int j = 0; j < 6; j++)
      {
        auto coeff = - _linearTerms[i * 6 + j];
        for (int k = 0; k < 6; k++)
        {
          auto index = i * 36 + j * 6 + k;
          coeff -= _quadAbsDerivs[index] * std::abs(_state(k));
          coeff -= _quadDerivs[index] * _state(k);
        }
        Dmat(i, j) = coeff;
      }
    }

    return Dmat;
  }

  /// \brief 3x3 skew-symmetric (cross-product) matrix from a 3-vector.
  ///
  /// S(v) * x = v x x  (cross product)
  ///
  /// \param[in] _v 3-vector
  /// \return 3x3 skew-symmetric matrix
  inline Eigen::Matrix3d skew3(const Eigen::Vector3d &_v)
  {
    Eigen::Matrix3d S;
    S <<       0, -_v(2),  _v(1),
          _v(2),       0, -_v(0),
         -_v(1),  _v(0),       0;
    return S;
  }

  /// \brief Build the added-mass Coriolis matrix C_A(v) for a full
  /// (non-diagonal) 6x6 added mass matrix, per Fossen (2011) eq. 6.43.
  ///
  /// This function uses the physical (positive) sign convention for M_A,
  /// matching the SDF `<fluid_added_mass>` specification.
  ///
  /// Given:
  ///   M_A = | M11  M12 |    v = | v1 |   (v1 = linear, v2 = angular)
  ///         | M21  M22 |        | v2 |
  ///
  /// The Coriolis matrix is:
  ///   C_A(v) = |       0          -S(M11*v1 + M12*v2) |
  ///            | -S(M11*v1+M12*v2) -S(M21*v1 + M22*v2) |
  ///
  /// The returned matrix is skew-symmetric: C_A + C_A^T = 0.
  ///
  /// \param[in] _Ma 6x6 added mass matrix (positive physical values)
  /// \param[in] _state 6x1 body-frame velocity [u,v,w,p,q,r]
  /// \return 6x6 Coriolis matrix C_A (skew-symmetric)
  inline Eigen::Matrix<double, 6, 6> buildFullCoriolisMatrix(
    const Eigen::Matrix<double, 6, 6> &_Ma,
    const Eigen::Matrix<double, 6, 1> &_state)
  {
    Eigen::Vector3d v1 = _state.head<3>();
    Eigen::Vector3d v2 = _state.tail<3>();

    Eigen::Matrix3d M11 = _Ma.block<3, 3>(0, 0);
    Eigen::Matrix3d M12 = _Ma.block<3, 3>(0, 3);
    Eigen::Matrix3d M21 = _Ma.block<3, 3>(3, 0);
    Eigen::Matrix3d M22 = _Ma.block<3, 3>(3, 3);

    Eigen::Vector3d a1 = M11 * v1 + M12 * v2;
    Eigen::Vector3d a2 = M21 * v1 + M22 * v2;

    Eigen::Matrix<double, 6, 6> C =
      Eigen::Matrix<double, 6, 6>::Zero();
    C.block<3, 3>(0, 3) = -skew3(a1);
    C.block<3, 3>(3, 0) = -skew3(a1);
    C.block<3, 3>(3, 3) = -skew3(a2);

    return C;
  }


  /// \brief A force on the link read from a table against one component
  /// of the velocity relative to the water: a measured resistance curve,
  /// or what is left of one once the damping terms have taken their part.
  struct ForceTable
  {
    /// \brief Index of the input in the state [u,v,w,p,q,r].
    int input{0};

    /// \brief Index in the wrench [x,y,z,k,m,n] of each output column.
    std::vector<int> outputs;

    /// \brief True when the table starts at an input of 0 with outputs of 0
    /// and an input below 0 gives the outputs of its magnitude, negated.
    bool odd{false};

    /// \brief Input values, strictly increasing.
    std::vector<double> inputs;

    /// \brief The outputs at each input, one row per input [N or N m].
    std::vector<std::vector<double>> rows;
  };

  /// \brief Read a force table from the text of its elements.
  /// \param[in] _input Velocity component: one of u v w p q r.
  /// \param[in] _outputs Wrench components, space separated: x y z k m n.
  /// \param[in] _symmetry "none" or "odd".
  /// \param[in] _points Rows of an input followed by one value per output.
  /// \param[out] _error Why the table was refused.
  /// \return The table, or nothing when the text does not describe one.
  inline std::optional<ForceTable> parseForceTable(
    const std::string &_input,
    const std::string &_outputs,
    const std::string &_symmetry,
    const std::string &_points,
    std::string &_error)
  {
    const std::string velocities = "uvwpqr";
    const std::string wrench = "xyzkmn";
    ForceTable table;
    if (_input.size() != 1 || velocities.find(_input) == std::string::npos)
    {
      _error = "<input> [" + _input + "] is not one of u v w p q r";
      return std::nullopt;
    }
    table.input = static_cast<int>(velocities.find(_input));

    std::istringstream outputs(_outputs);
    std::string name;
    while (outputs >> name)
    {
      if (name.size() != 1 || wrench.find(name) == std::string::npos)
      {
        _error = "<output> [" + name + "] is not one of x y z k m n";
        return std::nullopt;
      }
      const int output = static_cast<int>(wrench.find(name));
      if (std::find(table.outputs.begin(), table.outputs.end(), output) !=
          table.outputs.end())
      {
        _error = "<output> names [" + name + "] twice";
        return std::nullopt;
      }
      table.outputs.push_back(output);
    }
    if (table.outputs.empty())
    {
      _error = "<output> names no component";
      return std::nullopt;
    }

    if (_symmetry == "odd")
      table.odd = true;
    else if (_symmetry != "none")
    {
      _error = "<symmetry> [" + _symmetry + "] is not none or odd";
      return std::nullopt;
    }

    std::istringstream points(_points);
    std::vector<double> numbers;
    std::string word;
    while (points >> word)
    {
      double value{0.0};
      std::istringstream number(word);
      std::string rest;
      if (!(number >> value) || (number >> rest))
      {
        _error = "<points> holds [" + word + "], which is not a number";
        return std::nullopt;
      }
      numbers.push_back(value);
    }
    const std::size_t width = 1 + table.outputs.size();
    if (numbers.size() < 2 * width || numbers.size() % width != 0)
    {
      _error = "<points> needs at least two rows of " +
        std::to_string(width) + " numbers";
      return std::nullopt;
    }
    for (std::size_t i = 0; i < numbers.size(); i += width)
    {
      if (!table.inputs.empty() && numbers[i] <= table.inputs.back())
      {
        _error = "<points> inputs must increase";
        return std::nullopt;
      }
      table.inputs.push_back(numbers[i]);
      table.rows.emplace_back(numbers.begin() + i + 1,
                              numbers.begin() + i + width);
    }
    // An odd table that is not zero at 0 would push a body at rest one
    // way and flip at the slightest motion the other.
    if (table.odd && (table.inputs.front() != 0.0 ||
        std::any_of(table.rows.front().begin(), table.rows.front().end(),
                    [](const double _v) { return _v != 0.0; })))
    {
      _error = "<points> of an odd table start with an input of 0 and "
        "outputs of 0";
      return std::nullopt;
    }
    return table;
  }

  /// \brief The output a table writes that one of the others also writes.
  /// \param[in] _table The table.
  /// \param[in] _others The tables already read.
  /// \return The output's name, x y z k m or n, or empty when it shares none.
  inline std::string sharedOutput(const ForceTable &_table,
                                  const std::vector<ForceTable> &_others)
  {
    const std::string wrench = "xyzkmn";
    for (const auto &other : _others)
    {
      for (const int output : _table.outputs)
      {
        if (std::find(other.outputs.begin(), other.outputs.end(), output) !=
            other.outputs.end())
        {
          return std::string(1, wrench[output]);
        }
      }
    }
    return "";
  }

  /// \brief The wrench a force table puts on the link.
  ///
  /// Linear between points and held at the end values beyond them.
  ///
  /// \param[in] _table The table.
  /// \param[in] _state 6x1 body-frame velocity relative to the water
  /// [u,v,w,p,q,r]
  /// \return The wrench [x,y,z,k,m,n] in the body frame, as applied
  inline Eigen::Matrix<double, 6, 1> forceTableWrench(
    const ForceTable &_table,
    const Eigen::Matrix<double, 6, 1> &_state)
  {
    Eigen::Matrix<double, 6, 1> wrench =
      Eigen::Matrix<double, 6, 1>::Zero();
    double x = _state(_table.input);
    double sign = 1.0;
    if (_table.odd && x < 0.0)
    {
      x = -x;
      sign = -1.0;
    }

    const auto &in = _table.inputs;
    std::size_t lo = 0;
    double weight = 0.0;
    if (x <= in.front())
    {
      lo = 0;
    }
    else if (x >= in.back())
    {
      lo = in.size() - 1;
    }
    else
    {
      while (in[lo + 1] < x)
        ++lo;
      weight = (x - in[lo]) / (in[lo + 1] - in[lo]);
    }

    for (std::size_t c = 0; c < _table.outputs.size(); ++c)
    {
      double value = _table.rows[lo][c];
      if (weight > 0.0)
        value += weight * (_table.rows[lo + 1][c] - value);
      wrench(_table.outputs[c]) += sign * value;
    }
    return wrench;
  }

}  // namespace hydrodynamics
}  // namespace maritime
}  // namespace GZ_SIM_VERSION_NAMESPACE
}  // namespace sim
}  // namespace gz

#endif
