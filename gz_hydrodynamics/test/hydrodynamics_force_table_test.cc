/*
 * Copyright (C) 2026 Honu Robotics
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

// Force tables of the vendored hydrodynamics: how a table is read and what
// it gives between, beyond and below its points, and bodies in a running
// world that settle where a table's drag carries their thrust.
#include <gtest/gtest.h>

#include <array>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <gz/common/Console.hh>
#include <gz/common/Filesystem.hh>
#include <gz/math/Vector3.hh>

#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/TestFixture.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <spdlog/sinks/base_sink.h>

#include "HydrodynamicsUtils.hh"

using namespace gz;
using namespace sim;
namespace hydro = gz::sim::maritime::hydrodynamics;

namespace
{
/// \brief Parse a table that must parse.
/// \param[in] _input The input component.
/// \param[in] _outputs The output components.
/// \param[in] _symmetry none or odd.
/// \param[in] _points The rows.
/// \return The table.
hydro::ForceTable Table(const std::string &_input,
                        const std::string &_outputs,
                        const std::string &_symmetry,
                        const std::string &_points)
{
  std::string error;
  const auto table = hydro::parseForceTable(_input, _outputs, _symmetry,
                                            _points, error);
  EXPECT_TRUE(table.has_value()) << error;
  return table.value_or(hydro::ForceTable{});
}

/// \brief A state moving at one velocity component.
/// \param[in] _index Index in [u,v,w,p,q,r].
/// \param[in] _value Its value.
/// \return The state.
Eigen::Matrix<double, 6, 1> State(const int _index, const double _value)
{
  Eigen::Matrix<double, 6, 1> state = Eigen::Matrix<double, 6, 1>::Zero();
  state(_index) = _value;
  return state;
}

/// \brief The link of a model.
/// \param[in] _ecm The entity component manager.
/// \param[in] _model Model name.
/// \return Its link named "link".
Link LinkOf(const EntityComponentManager &_ecm, const std::string &_model)
{
  const Entity model = _ecm.EntityByComponents(components::Model(),
                                               components::Name(_model));
  return Link(Model(model).LinkByName(_ecm, "link"));
}

/// \brief What the server logs, kept for the test to count.
class Log : public spdlog::sinks::base_sink<std::mutex>
{
  /// \brief How many messages so far contain _text.
  /// \param[in] _text The text to look for.
  /// \return The count.
  public: std::size_t Count(const std::string &_text)
  {
    const std::lock_guard<std::mutex> lock(this->mutex_);
    std::size_t n = 0;
    for (const auto &line : this->lines)
      n += line.find(_text) != std::string::npos;
    return n;
  }

  // Documentation inherited
  protected: void sink_it_(const spdlog::details::log_msg &_msg) override
  {
    this->lines.emplace_back(_msg.payload.data(), _msg.payload.size());
  }

  // Documentation inherited
  protected: void flush_() override {}

  private: std::vector<std::string> lines;
};
}  // namespace

//////////////////////////////////////////////////
/// Linear between points, held beyond the ends, on the outputs named.
TEST(HydrodynamicsForceTable, InterpolatesAndHolds)
{
  const auto table = Table("v", "y n", "none", "-1 10 1  0 0 0  2 -40 -4");
  const auto at = [&](const double _v) {
    return hydro::forceTableWrench(table, State(1, _v));
  };
  EXPECT_DOUBLE_EQ(-20.0, at(1.0)(1));
  EXPECT_DOUBLE_EQ(-2.0, at(1.0)(5));
  EXPECT_DOUBLE_EQ(5.0, at(-0.5)(1));
  EXPECT_DOUBLE_EQ(10.0, at(-3.0)(1));
  EXPECT_DOUBLE_EQ(-40.0, at(5.0)(1));
  EXPECT_DOUBLE_EQ(-4.0, at(5.0)(5));
  // Nothing on the components not named, and nothing from the others.
  EXPECT_DOUBLE_EQ(0.0, at(1.0)(0));
  EXPECT_DOUBLE_EQ(0.0, at(1.0)(2));
  EXPECT_DOUBLE_EQ(0.0,
      hydro::forceTableWrench(table, State(0, 1.0)).norm());
}

//////////////////////////////////////////////////
/// An odd table answers a negative input with its magnitude, negated.
TEST(HydrodynamicsForceTable, OddMirrorsBelowZero)
{
  const auto table = Table("u", "x", "odd", "0 0  1 -10  2 -40");
  EXPECT_DOUBLE_EQ(-25.0,
      hydro::forceTableWrench(table, State(0, 1.5))(0));
  EXPECT_DOUBLE_EQ(25.0,
      hydro::forceTableWrench(table, State(0, -1.5))(0));
  EXPECT_DOUBLE_EQ(0.0, hydro::forceTableWrench(table, State(0, 0.0))(0));
}

//////////////////////////////////////////////////
/// Text that does not describe a table is refused, with a reason.
TEST(HydrodynamicsForceTable, RefusesBadText)
{
  const std::map<std::string, std::array<std::string, 4>> bad{
    {"input", {"s", "x", "none", "0 0 1 1"}},
    {"no output", {"u", "", "none", "0 0 1 1"}},
    {"output", {"u", "x q", "none", "0 0 0 1 1 1"}},
    {"output twice", {"u", "x x", "none", "0 0 0 1 1 1"}},
    {"symmetry", {"u", "x", "even", "0 0 1 1"}},
    {"one row", {"u", "x", "none", "0 0"}},
    {"short row", {"u", "x", "none", "0 0 1 1 2"}},
    {"not a number", {"u", "x", "none", "0 0 1 one"}},
    {"not increasing", {"u", "x", "none", "0 0 0 1"}},
    {"odd below zero", {"u", "x", "odd", "-1 0 1 1"}},
    {"odd above zero", {"u", "x", "odd", "1 -10 2 -40"}},
    {"odd not zero at zero", {"u", "x", "odd", "0 -5 2 -40"}},
  };
  for (const auto &[name, text] : bad)
  {
    std::string error;
    EXPECT_FALSE(hydro::parseForceTable(text[0], text[1], text[2], text[3],
                                        error).has_value()) << name;
    EXPECT_FALSE(error.empty()) << name;
  }
}

//////////////////////////////////////////////////
/// Boxes with the table's drag alone settle where it carries their push,
/// ahead and astern, on two tables at once, and on two tables that split
/// one axis between them. One pushed by nothing in a current settles at the
/// water's speed: the table reads the velocity through the water. A table
/// that does not parse disables the plugin, so its good table adds nothing
/// either: that box keeps accelerating, and the plugin says so once, at
/// load, and nothing after.
TEST(HydrodynamicsForceTable, SettlesWhereTheTableCarriesTheThrust)
{
  common::Console::SetVerbosity(1);
  const auto log = std::make_shared<Log>();
  common::Console::Root().RawLogger().sinks().push_back(log);

  TestFixture fixture(common::joinPaths(TEST_WORLD_DIR, "force_table.sdf"));
  const std::map<std::string, math::Vector3d> push{
    {"ahead", {25, 0, 0}}, {"astern", {-25, 0, 0}},
    {"two_tables", {25, 25, 0}}, {"in_current", {0, 0, 0}},
    {"bad_table", {25, 0, 0}}, {"split_axis", {25, 0, 0}}};
  std::map<std::string, math::Vector3d> velocity;
  fixture.OnPreUpdate([&](const UpdateInfo &, EntityComponentManager &_ecm)
  {
    for (const auto &[name, force] : push)
      LinkOf(_ecm, name).AddWorldForce(_ecm, force);
  }).OnPostUpdate([&](const UpdateInfo &, const EntityComponentManager &_ecm)
  {
    for (const auto &[name, force] : push)
    {
      if (const auto v = LinkOf(_ecm, name).WorldLinearVelocity(_ecm))
        velocity[name] = *v;
    }
  }).Finalize();
  const int steps{8000};
  fixture.Server()->Run(true, steps, false);

  // -10 - 30 * 0.5 = -25 N at 1.5 m/s.
  EXPECT_NEAR(1.5, velocity["ahead"].X(), 1e-2);
  EXPECT_NEAR(-1.5, velocity["astern"].X(), 1e-2);
  EXPECT_NEAR(1.5, velocity["two_tables"].X(), 1e-2);
  EXPECT_NEAR(1.5, velocity["two_tables"].Y(), 1e-2);
  EXPECT_NEAR(1.5, velocity["split_axis"].X(), 1e-2);
  EXPECT_NEAR(1.0, velocity["in_current"].X(), 1e-2);
  // 25 N on 10 kg for the whole run.
  EXPECT_NEAR(2.5 * steps * 1e-3, velocity["bad_table"].X(), 0.1);
  EXPECT_EQ(1u, log->Count("<force_table>"));
  EXPECT_EQ(1u, log->Count("Model [bad_table] link [link]: <force_table> 2 "
                           "is invalid: <input> [s] is not one of"));
  EXPECT_EQ(0u, log->Count("no linear vel"));
}
