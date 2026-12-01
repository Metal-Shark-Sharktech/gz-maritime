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

#include <gtest/gtest.h>

#include <chrono>
#include <memory>
#include <optional>
#include <string>

#include <gz/math/Inertial.hh>
#include <gz/math/MassMatrix3.hh>
#include <gz/math/Pose3.hh>
#include <gz/math/Vector3.hh>
#include <gz/msgs/Utility.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/EventManager.hh>
#include <gz/sim/Types.hh>
#include <gz/sim/components/AngularVelocity.hh>
#include <gz/sim/components/ExternalWorldWrenchCmd.hh>
#include <gz/sim/components/Inertial.hh>
#include <gz/sim/components/LinearVelocity.hh>
#include <gz/sim/components/Link.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/sim/components/Wind.hh>
#include <gz/sim/components/World.hh>
#include <sdf/SDFImpl.hh>
#include <sdf/parser.hh>

#include "gz/sim/components/OceanCurrentfield.hh"
#include "gz/sim/ocean_current/OceanCurrentfield.hh"
#include "LiftDrag.hh"

using namespace gz;
using namespace sim;

namespace
{
/// \brief What the world around the foil holds.
struct Scene
{
  /// \brief The ocean current, the direction it sets toward in degrees and
  /// its speed in m/s; none if unset.
  public: std::optional<std::pair<double, double>> current;

  /// \brief The velocity of gz-sim's wind entity, world frame, m/s.
  public: math::Vector3d wind;

  /// \brief The velocity of the foil, world frame, m/s.
  public: math::Vector3d velocity;
};

/// \brief A rudder-sized foil in water: lift at zero incidence, forward +x.
/// \return The plugin element.
sdf::ElementPtr FoilElement()
{
  const std::string text =
    "<?xml version='1.0'?><sdf version='1.9'><model name='m'>"
    "<plugin filename='gz-maritime-lift-drag-system'"
    " name='gz::sim::maritime::LiftDrag'>"
    "<link_name>foil</link_name><air_density>1025</air_density>"
    "<area>0.1</area><a0>0.2</a0><cla>2.8</cla><cda>0.1</cda>"
    "<cp>0 0 0</cp><forward>1 0 0</forward><upward>0 1 0</upward>"
    "</plugin></model></sdf>";
  auto root = std::make_shared<sdf::SDF>();
  sdf::init(root);
  if (!sdf::readString(text, root))
    return nullptr;
  return root->Root()->GetElement("model")->GetElement("plugin");
}

/// \brief The force on the foil after one step in a scene.
/// \param[in] _scene The world and the foil's velocity.
/// \return The force, world frame, N.
math::Vector3d FoilForce(const Scene &_scene)
{
  EntityComponentManager ecm;
  EventManager events;

  const Entity world = ecm.CreateEntity();
  ecm.CreateComponent(world, components::World());
  if (_scene.current)
  {
    ocean_current::OceanCurrentfieldData data;
    data.params.direction = _scene.current->first;
    data.params.speed = _scene.current->second;
    data.generation = 1;
    ecm.CreateComponent(world, components::OceanCurrentfield(data));
  }

  const Entity wind = ecm.CreateEntity();
  ecm.CreateComponent(wind, components::Wind());
  ecm.CreateComponent(wind, components::WorldLinearVelocity(_scene.wind));

  const Entity model = ecm.CreateEntity();
  ecm.CreateComponent(model, components::Model());
  ecm.CreateComponent(model, components::Name("m"));
  ecm.CreateComponent(model, components::ParentEntity(world));

  const Entity link = ecm.CreateEntity();
  ecm.CreateComponent(link, components::Link());
  ecm.CreateComponent(link, components::Name("foil"));
  ecm.CreateComponent(link, components::ParentEntity(model));
  ecm.CreateComponent(link, components::WorldPose(math::Pose3d::Zero));
  ecm.CreateComponent(link,
      components::WorldLinearVelocity(_scene.velocity));
  ecm.CreateComponent(link,
      components::WorldAngularVelocity(math::Vector3d::Zero));
  math::Inertiald inertial;
  inertial.SetMassMatrix(math::MassMatrix3d(1.0, {1, 1, 1}, {0, 0, 0}));
  ecm.CreateComponent(link, components::Inertial(inertial));

  const auto sdf = FoilElement();
  EXPECT_NE(nullptr, sdf);
  maritime::LiftDrag foil;
  foil.Configure(model, sdf, ecm, events);

  UpdateInfo info;
  info.dt = std::chrono::milliseconds(1);
  info.simTime = std::chrono::milliseconds(1);
  info.paused = false;
  foil.PreUpdate(info, ecm);

  const auto *wrench = ecm.Component<components::ExternalWorldWrenchCmd>(link);
  return wrench ? msgs::Convert(wrench->Data().force()) : math::Vector3d::Zero;
}
}  // namespace

//////////////////////////////////////////////////
/// Without a current, the foil feels its own speed through the water.
TEST(LiftDrag, AFoilMovingThroughStillWaterIsLoaded)
{
  EXPECT_GT(FoilForce({std::nullopt, {}, {2, 0, 0}}).Length(), 10.0);
}

//////////////////////////////////////////////////
/// A foil held still in a 2 m/s current setting west feels what it would
/// moving east at 2 m/s through still water.
TEST(LiftDrag, AFoilAtRestInACurrentIsLoaded)
{
  const auto still = FoilForce({std::nullopt, {}, {2, 0, 0}});
  const auto held = FoilForce({std::make_pair(270.0, 2.0), {}, {0, 0, 0}});
  EXPECT_GT(held.Length(), 10.0);
  EXPECT_NEAR(0.0, (held - still).Length(), 1e-6);
}

//////////////////////////////////////////////////
/// A foil carried by the current has no water flowing past it.
TEST(LiftDrag, AFoilDriftingWithTheCurrentIsNotLoaded)
{
  EXPECT_NEAR(0.0,
      FoilForce({std::make_pair(90.0, 2.0), {}, {2, 0, 0}}).Length(), 1e-9);
}

//////////////////////////////////////////////////
/// gz-sim's wind entity carries the air wind; a foil in the water ignores it.
TEST(LiftDrag, TheWindEntityChangesNothing)
{
  EXPECT_NEAR(0.0,
      FoilForce({std::nullopt, {-5, 0, 0}, {0, 0, 0}}).Length(), 1e-9);
  const auto calm = FoilForce({std::make_pair(270.0, 1.0), {}, {1, 0, 0}});
  const auto windy =
      FoilForce({std::make_pair(270.0, 1.0), {-5, 3, 0}, {1, 0, 0}});
  EXPECT_GT(calm.Length(), 10.0);
  EXPECT_NEAR(0.0, (windy - calm).Length(), 1e-9);
}
